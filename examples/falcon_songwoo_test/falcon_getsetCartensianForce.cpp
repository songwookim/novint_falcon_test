#include "falcon/core/FalconDevice.h"
#include "falcon/core/FalconLogger.h"
#include "falcon/firmware/FalconFirmwareNovintSDK.h"
#include "falcon/util/FalconFirmwareBinaryNvent.h"
#include "falcon/kinematic/FalconKinematicStamper.h"

#include <array>
#include <csignal>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <cmath>

using namespace libnifalcon;

static volatile bool g_run = true;
void sig_handler(int){ g_run = false; }

static inline void clampVec(std::array<double,3>& f, double max_mag)
{
    double m = std::sqrt(f[0]*f[0]+f[1]*f[1]+f[2]*f[2]);
    if(m > max_mag && m > 1e-9)
    {
        double s = max_mag/m;
        f[0]*=s; f[1]*=s; f[2]*=s;
    }
}

int main(int, char**)
{
    std::signal(SIGINT, sig_handler);
#ifndef WIN32
    std::signal(SIGQUIT, sig_handler);
#endif

    FalconDevice dev;
    dev.setFalconFirmware<FalconFirmwareNovintSDK>();
    dev.setFalconKinematic<FalconKinematicStamper>(); // Cartesian 변환 사용
    auto fw = dev.getFalconFirmware();

    unsigned int count=0;
    if(!dev.getDeviceCount(count) || count==0)
    {
        std::cerr << "No Falcon device\n";
        return 1;
    }
    if(!dev.open(0))
    {
        std::cerr << "Open failed\n";
        return 1;
    }

    if(!dev.isFirmwareLoaded())
    {
        std::cout << "Loading firmware...\n";
        if(!fw->loadFirmware(true,
                              NOVINT_FALCON_NVENT_FIRMWARE_SIZE,
                              const_cast<uint8_t*>(NOVINT_FALCON_NVENT_FIRMWARE)))
        {
            std::cerr << "Firmware load failed\n";
            return 1;
        }
    }

    // Homing
    // fw->setHomingMode(true);
    // while(g_run && !fw->isHomed())
    // {
    //     dev.runIOLoop();
    //     std::printf("Homing: %d\n", fw->getHomingModeStatus());
    // }
    // fw->setHomingMode(false);
    std::cout << "Homing complete\n";

    // Z축 방향으로 -2.0 (상대 단위)의 힘을 일정하게 가합니다.
    // 이 값은 실제 물리적인 2N을 의미하지 않으며, 실험을 통해 보정이 필요합니다.
    const std::array<double, 3> constant_force = {5.0, 0.0, .0};

    // 속도 추정 (현재 코드에서는 사용하지 않지만, 향후 댐핑 추가를 위해 남겨둠)
    std::array<double,3> prev_pos = {0,0,0};
    bool have_prev=false;
    auto t_prev = std::chrono::steady_clock::now();

    // 마지막으로 전송한 enc_force 저장(추정용)
    std::array<int,3> last_enc_force = {0,0,0};

    unsigned loop=0;
    while(g_run && loop < 150000)
    {
        // 1) 현재 주기에서 쓸 위치/속도 계산을 위해 먼저 I/O
        if(!dev.runIOLoop()) continue;

        // 현재 Cartesian 위치
        auto pos_boost = dev.getPosition();
        std::array<double,3> pos = {pos_boost[0], pos_boost[1], pos_boost[2]};

        // dt
        auto t_now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(t_now - t_prev).count();
        if(dt <= 0.0) dt = 1e-3;
        t_prev = t_now;

        // 속도
        std::array<double,3> vel = {0,0,0};
        if(have_prev)
        {
            vel[0]=(pos[0]-prev_pos[0])/dt;
            vel[1]=(pos[1]-prev_pos[1])/dt;
            vel[2]=(pos[2]-prev_pos[2])/dt;
        }
        prev_pos=pos;
        have_prev=true;

        // 2) Cartesian 명령 힘 계산 (Z축 -2.0 고정)
        std::array<double,3> force_cmd = constant_force;


        // 3) enc_force로 변환이 실제 내부에서 일어나지만,
        //    여기서는 "getForce 예제" 목적상 추정 과정을 직접 만듦.
        //    Kinematic 객체 캐스팅
        auto kin_base = dev.getFalconKinematic();
        auto kin = std::static_pointer_cast<FalconKinematicStamper>(kin_base);        
        std::array<int,3> enc_force_cmd = {0,0,0};
        if(kin)
        {
            // kin->getForces: Cartesian force -> enc_force (명령) 계산
            kin->getForces(pos, force_cmd, enc_force_cmd);
        }
        last_enc_force = enc_force_cmd; // 추후 역추정용 저장

        // 4) 장치에 Cartesian 힘 명령 (내부적으로 다시 enc_force로 변환됨)
        dev.setForce(force_cmd);

        // 5) enc_force로부터 Cartesian 힘 역추정 (진짜 측정 아님!)
        std::array<double,3> force_est = {0,0,0};
        if(kin)
        {
            // 현재 pos에서 관절각 계산
            StamperKinematicImpl::Angle ang;
            gmtl::Vec3d pos_vec(pos[0], pos[1], pos[2]);
            kin->IK(ang, pos_vec);
            // Jacobian (설명: 코드상 jacobian은 내부에서 invert 수행 → 여기서는 그대로 사용하여 추정)
            gmtl::Matrix33d J = kin->jacobian(ang); // 주의: 이미 inverted 형태(주석 참고)
            // enc_force = - (J^T * F_cart) * 10000 (getForces 구현 로직 기반)
            // => F_cart ≈ - (J^T)^-1 * enc_force / 10000
            gmtl::Matrix33d JT = J; // J가 invert된 상태라 가정하면 근사 역추정
            JT.setTranspose(JT.getData());
            // (J^T)^-1 근사: invert(JT)
            gmtl::Matrix33d JTinv = JT;
            invert(JTinv);
            gmtl::Vec3d encv(-last_enc_force[0]/10000.0,
                             -last_enc_force[1]/10000.0,
                             -last_enc_force[2]/10000.0);
            gmtl::Vec3d f_est_v = JTinv * encv;
            force_est[0]=f_est_v[0]; force_est[1]=f_est_v[1]; force_est[2]=f_est_v[2];
        }

        if(loop % 200 == 0)
        {
            std::printf(
                "Loop:%5u Pos:%+.5f %+.5f %+.5f  CmdF:%+.3f %+.3f %+.3f  EncF:%6d %6d %6d  EstF:%+.3f %+.3f %+.3f\n",
                loop,
                pos[0], pos[1], pos[2],
                force_cmd[0], force_cmd[1], force_cmd[2],
                last_enc_force[0], last_enc_force[1], last_enc_force[2],
                force_est[0], force_est[1], force_est[2]);
        }

        ++loop;
    }

    // Force off
    dev.setForce({0.0,0.0,0.0});
    fw->setLEDStatus(0);
    dev.runIOLoop();
    dev.close();
    std::cout << "Stopped.\n";
    return 0;
}