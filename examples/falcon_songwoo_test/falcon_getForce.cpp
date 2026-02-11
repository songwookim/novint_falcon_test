#include "falcon/core/FalconDevice.h"
#include "falcon/core/FalconLogger.h"
#include "falcon/firmware/FalconFirmwareNovintSDK.h"
#include "falcon/util/FalconFirmwareBinaryNvent.h"
#include <array>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <chrono>

using namespace libnifalcon;

static volatile bool g_run = true;

void sig_handler(int) {
    g_run = false;
}

int main(int, char**) {
    std::signal(SIGINT, sig_handler);
#ifndef WIN32
    std::signal(SIGQUIT, sig_handler); 
#endif

    FalconDevice dev;
    dev.setFalconFirmware<FalconFirmwareNovintSDK>();
    auto fw = dev.getFalconFirmware();

    unsigned int count = 0;
    if (!dev.getDeviceCount(count) || count == 0) {
        std::cerr << "No falcon device found" << std::endl;
        return 1;
    }

    if (!dev.open(0)) {
        std::cerr << "Failed to open falcon 0" << std::endl;
        return 1;
    }

    // Load firmware if needed
    if (!dev.isFirmwareLoaded()) {
        std::cout << "Loading firmware..." << std::endl;
        if (!fw->loadFirmware(true, NOVINT_FALCON_NVENT_FIRMWARE_SIZE,
                               const_cast<uint8_t*>(NOVINT_FALCON_NVENT_FIRMWARE))) {
            std::cerr << "Firmware load failed" << std::endl;
            dev.close();
            return 1;
        }
    }

    // Home the device
    fw->setHomingMode(true);
    while (g_run && !fw->isHomed()) {
        dev.runIOLoop();
        std::printf("Homing status: %d\n", fw->getHomingModeStatus());
    }
    fw->setHomingMode(false);

    // 각 조인트(force encoder 단위) 직접 제어 예제.
    // 아래에서는 X 방향 2N에 해당한다고 가정한 값을 0번 조인트에만 적용합니다.
    // 주의: 2N 값은 장치/보정 상태에 따라 체감이 달라 실제 2N과 일치하지 않습니다.
    const double force_x = 2.0; // N
    const double force_y = 0.0;
    const double force_z = 0.0;

    // 주: 조인트 힘 제어만 사용할 것이므로 키네마틱 모델은 필요 없습니다.

    unsigned int loops = 0;
    while(g_run && loops < 20000) {
        if(!dev.runIOLoop()) continue;

        // 현재 엔코더 -> 각도 -> Jacobian 추정 경로 (간단화; 정확한 IK 각도 추정은 생략)
        auto enc = fw->getEncoderValues();

    // 여기서는 키네마틱 변환 없이 0번 조인트에만 힘을 직접 인가합니다.

        // 임시 스케일: 1N ≈ 500 encoder force (사용자가 이전 실험으로 조정 가능)
        const double encoder_per_newton = 500.0;
        int fx_enc = static_cast<int>(force_x * encoder_per_newton);
        // if(fx_enc > 1200) fx_enc = 1200; // 안전 클램프
        // if(fx_enc < -1200) fx_enc = -1200;
        fx_enc = 4000;
        std::array<int,3> f_enc = { fx_enc, 0, 0 };
        fw->setForces(f_enc);

    std::printf("Loop:%6u | Enc:%6d %6d %6d | Desired(approx N):(%.2f %.2f %.2f) | EncForce:%5d %5d %5d\n",
                    loops, enc[0], enc[1], enc[2],
                    force_x, force_y, force_z,
                    f_enc[0], f_enc[1], f_enc[2]);
        ++loops;
    }

    fw->setForces({0,0,0});
    fw->setLEDStatus(0);
    dev.runIOLoop();
    dev.close();
    return 0;
}
