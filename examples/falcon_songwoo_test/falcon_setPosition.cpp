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
    // fw->setHomingMode(true);
    // while (g_run && !fw->isHomed()) {
    //     dev.runIOLoop();
    //     std::printf("Homing status: %d\n", fw->getHomingModeStatus());
    // }
    // fw->setHomingMode(false);

    // Target encoder ticks
    const std::array<int, 3> enc_target = {-500, -500, -500};
    std::cout << "Driving encoders to {" << enc_target[0] << ", " << enc_target[1]
              << ", " << enc_target[2] << "}" << std::endl;

    // Simple P/PD gains (tune carefully). Start small for safety.
    const double Kp = 10;        // force per tick error
    const double Kd = 0.1;       // damping on encoder velocity
    const int force_limit = 0; // safe clamp (firmware max ~4096)

    std::array<int, 3> enc_prev = {0, 0, 0};
    bool have_prev = false;
    unsigned int loops = 0;
    unsigned int stable_count = 0;
    auto t_prev = std::chrono::steady_clock::now();
    while (g_run && loops < 20000) {
        if (!dev.runIOLoop()) continue;

        auto enc = fw->getEncoderValues();

        // dt in seconds
        auto t_now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(t_now - t_prev).count();
        if (dt <= 0.0) dt = 1e-3;
        t_prev = t_now;

        // Encoder velocity (ticks/s)
        std::array<double, 3> vel = {0.0, 0.0, 0.0};
        if (have_prev) {
            vel[0] = (enc[0] - enc_prev[0]) / dt;
            vel[1] = (enc[1] - enc_prev[1]) / dt;
            vel[2] = (enc[2] - enc_prev[2]) / dt;
        }
        enc_prev = enc;
        have_prev = true;

        // P/PD control in encoder space → firmware force per axis
        std::array<int, 3> f_enc = {0, 0, 0};
        for (int i = 0; i < 3; ++i) {
            double err = static_cast<double>(enc_target[i] - enc[i]);
            double u = Kp * err - Kd * vel[i];
            // Clamp force
            if (u > force_limit) u = force_limit;
            if (u < -force_limit) u = -force_limit;
            f_enc[i] = static_cast<int>(-u);
        }

        fw->setForces(f_enc);

        // Log
        std::printf("Loops: %8u | Enc: %6d %6d %6d | Err: %6d %6d %6d | Force: %5d %5d %5d\n",
                    loops,
                    enc[0], enc[1], enc[2],
                    enc_target[0] - enc[0], enc_target[1] - enc[1], enc_target[2] - enc[2],
                    f_enc[0], f_enc[1], f_enc[2]);

        // Check convergence (within ±5 ticks for a while)
        bool ok = (std::abs(enc_target[0] - enc[0]) <= 5) &&
                  (std::abs(enc_target[1] - enc[1]) <= 5) &&
                  (std::abs(enc_target[2] - enc[2]) <= 5);
        if (ok) ++stable_count; else stable_count = 0;
        // if (stable_count > 200) {
        //     std::cout << "Reached target encoders (stable)." << std::endl;
        //     break;
        // }
        ++loops;
    }

    // Turn off force and LEDs, one final IO
    fw->setForces({0, 0, 0});
    fw->setLEDStatus(0);
    dev.runIOLoop();
    dev.close();
    return 0;
}
