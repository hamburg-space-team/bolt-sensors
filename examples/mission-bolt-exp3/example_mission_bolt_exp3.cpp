#include <array>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <span>
#include <utility>

#include "delay.hpp"
#include "device_base.hpp"
#include "errors.hpp"
#include "icm42686.hpp"
#include "logger.hpp"

#include "mmc5983ma.hpp"
#include "tmp117.hpp"

#ifdef BUILD_TARGET_HARDWARE

#include "cmsis_i2c_bus.hpp"

#include "main.h" // IWYU pragma: keep

namespace {

    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): written by SysTick
    volatile uint32_t tick_ms = 0U;

    // a byte at 115200 takes 87 us; the bound only keeps a dead UART from hanging the loop
    constexpr uint32_t UART_BYTE_POLLS = 10000U;

    // M0+: no DWT, so the error timestamps come from SysTick
    uint32_t now_us() {
        const uint32_t per_us = SystemCoreClock / 1000000U;
        uint32_t ms = 0U;
        uint32_t val = 0U;

        // a tick between the two reads would pair a new ms with an old VAL
        do {
            ms = tick_ms;
            val = SysTick->VAL;
        } while (ms != tick_ms);

        return (ms * 1000U) + ((SysTick->LOAD - val) / per_us);
    }

} // namespace

// NOLINTNEXTLINE(readability-identifier-naming): vector table name
extern "C" void SysTick_Handler(void) {
    tick_ms = tick_ms + 1U;
}

// USART1 (PA9/PA10), 115200 8N1, set up and enabled by MX_USART1_UART_Init
void board_uart_transmit(const uint8_t* data, std::size_t length) {
    for (std::size_t i = 0U; i < length; ++i) {
        for (uint32_t n = 0U; LL_USART_IsActiveFlag_TXE_TXFNF(USART1) == 0U && n < UART_BYTE_POLLS; n++) {
        }

        LL_USART_TransmitData8(USART1, data[i]);
    }
}

#else

#include <chrono>

#include "mock_i2c_bus.hpp"
#include "mock_sensors.hpp"

#endif

void print_error(const Sensor::Error& e, const char* component_name) {
    Logger::println("===== %s Error =====\x1B[K", component_name);
    Logger::println("  Code:      %u\x1B[K", std::to_underlying(e.code));
    Logger::println("  Line:      %u\x1B[K", e.line);
    Logger::println("  Timestamp: %" PRIu32 " us\x1B[K", e.timestamp_us);

    Logger::print("  Trace:     [");
    for (uint8_t i = 0U; i < e.depth; ++i) {
        Logger::print("0x%02X%s", std::to_underlying(e.trace[i]), (i < e.depth - 1U) ? " <- " : "");
    }
    Logger::println("]%s\x1B[K", e.truncated ? " (TRUNCATED)" : "");

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-union-access)
    Logger::println("  Context:   0x%08" PRIX32 "\x1B[K", e.context.raw);
}

void float_to_string(float value, std::span<char> out) {
    if (out.empty()) {
        return;
    }

    const char* sign = (value < 0.0F) ? "-" : "+";

    const auto scaled = static_cast<uint32_t>(std::lroundf(std::abs(value) * 100.0F));
    const uint32_t whole = scaled / 100U;
    const uint32_t frac = scaled % 100U;

    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg, hicpp-vararg)
    std::snprintf(out.data(), out.size(), "%s%u.%02u", sign, static_cast<unsigned>(whole), static_cast<unsigned>(frac));
}

#ifdef BUILD_TARGET_HARDWARE
extern "C" int app_main(void) { // NOLINT(readability-function-cognitive-complexity)
    Logger::init(board_uart_transmit);

    // 1 ms SysTick with interrupt: now_us() and LL_mDelay() both run on it
    (void)SysTick_Config(SystemCoreClock / 1000U);

    Sensor::ErrorClock::now_us = now_us;
    Sensor::ErrorClock::now_cycles = now_us; // the us clock doubles as the retry clock
    Sensor::ErrorClock::cycles_per_us = 1U;

    Sensor::CmsisI2CBus bus(&Driver_I2C1, []() noexcept -> uint32_t { return tick_ms; });

    if (const auto r = bus.init(); !r) {
        print_error(r.error(), "CmsisI2CBus");
        return -1;
    }
#else
int main() { // NOLINT(readability-function-cognitive-complexity)
    static const auto program_start = std::chrono::steady_clock::now();

    Sensor::ErrorClock::now_us = []() -> uint32_t {
        return static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - program_start)
                .count());
    };
    Sensor::ErrorClock::now_cycles = []() -> uint32_t {
        return static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - program_start)
                .count());
    };
    Sensor::ErrorClock::cycles_per_us = 1000U;

    Sensor::MockI2CBus bus;

    if (const auto r = bus.init({{Sensor::TMP117::DEFAULT_ADDR, MockSensors::tmp117_regs()},
                                 {Sensor::MMC5983MA::DEFAULT_ADDR, MockSensors::mmc5983ma_regs()},
                                 {Sensor::ICM42686::DEFAULT_ADDR, MockSensors::icm42686_regs()}});
        !r) {
        print_error(r.error(), "MockI2CBus");
        return -1;
    }

    if (const auto r = bus.init_memory({{Sensor::MMC5983MA::DEFAULT_ADDR, MockSensors::mmc5983ma_memory()},
                                        {Sensor::ICM42686::DEFAULT_ADDR, MockSensors::icm42686_memory()}});
        !r) {
        print_error(r.error(), "MockI2CBus");
        return -1;
    }
#endif
    Sensor::DeviceBase::set_wait_ms(delay);

    Sensor::TMP117 tmp117(bus);
    if (const auto r = tmp117.init(); !r) {
        print_error(r.error(), "TMP117");
        return -1;
    }

    Sensor::MMC5983MA mmc5983ma(bus, Sensor::MMC5983MA::Mode::CONTINUOUS);
    if (const auto r = mmc5983ma.init(); !r) {
        print_error(r.error(), "MMC5983MA");
        return -1;
    }

    Sensor::ICM42686 icm42686(bus);
    if (const auto r = icm42686.init(); !r) {
        print_error(r.error(), "ICM42686");
        return -1;
    }

    Logger::print("\x1B[2J"); // erase the entire serial screen

    while (true) {
        Logger::print("\x1B[H"); // move cursor to the start
        Logger::println("");

        // TMP117
        {
            const auto temp_sample = tmp117.read();

            if (!temp_sample) {
                print_error(temp_sample.error(), "TMP117");
            } else {
                const float temp_c = temp_sample->celsius();
                const float temp_f = temp_sample->fahrenheit();
                const float temp_k = temp_sample->kelvin();

                std::array<char, 16> c{}, f{}, k{};
                float_to_string(temp_c, c);
                float_to_string(temp_f, f);
                float_to_string(temp_k, k);

                Logger::println("TMP117\t\tRAW\t%+7d    |    TEMP\tC %7s\tF %7s\tK %7s  \x1B[K", temp_sample->raw_value,
                                c.data(), f.data(), k.data());
            }
        }

        Logger::println("");

        // MMC5983MA
        {
            const auto magn_sample = mmc5983ma.read();

            if (!magn_sample) {
                print_error(magn_sample.error(), "MMC5983MA");
            } else {
                std::array<char, 16> mx{}, my{}, mz{}, magn_mag{};
                float_to_string(magn_sample->magn_g_x(), mx);
                float_to_string(magn_sample->magn_g_y(), my);
                float_to_string(magn_sample->magn_g_z(), mz);
                float_to_string(magn_sample->magn_g_mag(), magn_mag);

                std::array<char, 16> heading{}, mx_ut{}, my_ut{}, mz_ut{}, magn_ut_mag{};
                float_to_string(magn_sample->magn_heading_deg(), heading);
                float_to_string(magn_sample->magn_ut_x(), mx_ut);
                float_to_string(magn_sample->magn_ut_y(), my_ut);
                float_to_string(magn_sample->magn_ut_z(), mz_ut);
                float_to_string(magn_sample->magn_ut_mag(), magn_ut_mag);

                Logger::println("MMC5983MA\tRAW\t%+7d\t%+7d\t%+7d  |  HDG %7s deg \x1B[K", magn_sample->raw_mx,
                                magn_sample->raw_my, magn_sample->raw_mz, heading.data());
                Logger::println("%-9s\tGAUSS\t%7s\t%7s\t%7s  |  |M| %7s \x1B[K", "", mx.data(), my.data(), mz.data(),
                                magn_mag.data());
                Logger::println("%-9s\tuT\t%7s\t%7s\t%7s  |  |M| %7s \x1B[K", "", mx_ut.data(), my_ut.data(),
                                mz_ut.data(), magn_ut_mag.data());
            }
        }

        Logger::println("");

        // ICM42686
        {
            const auto imu_sample = icm42686.read();

            if (!imu_sample) {
                print_error(imu_sample.error(), "ICM42686");
            } else {
                std::array<char, 16> ax{}, ay{}, az{}, accel_mag{};
                float_to_string(imu_sample->accel_g_x(), ax);
                float_to_string(imu_sample->accel_g_y(), ay);
                float_to_string(imu_sample->accel_g_z(), az);
                float_to_string(imu_sample->accel_g_mag(), accel_mag);

                std::array<char, 16> gx{}, gy{}, gz{}, gyro_mag{};
                float_to_string(imu_sample->gyro_dps_x(), gx);
                float_to_string(imu_sample->gyro_dps_y(), gy);
                float_to_string(imu_sample->gyro_dps_z(), gz);
                float_to_string(imu_sample->gyro_dps_mag(), gyro_mag);

                Logger::println("ICM42686\tACCEL\t%+7d\t%+7d\t%+7d  |%7s %7s %7s g    |  |A| = %7s g \x1B[K",
                                imu_sample->raw_ax, imu_sample->raw_ay, imu_sample->raw_az, ax.data(), ay.data(),
                                az.data(), accel_mag.data());

                Logger::println("%-9s\tGYRO\t%+7d\t%+7d\t%+7d  |%7s %7s %7s dps  |  |W| = %7s dps \x1B[K", "",
                                imu_sample->raw_gx, imu_sample->raw_gy, imu_sample->raw_gz, gx.data(), gy.data(),
                                gz.data(), gyro_mag.data());
            }
        }

        Logger::print("\x1B[J"); // erase leftover lines

        if (tmp117.is_failed() && tmp117.retry_due()) {
            (void)tmp117.init();
        }
        if (mmc5983ma.is_failed() && mmc5983ma.retry_due()) {
            (void)mmc5983ma.init();
        }
        if (icm42686.is_failed() && icm42686.retry_due()) {
            (void)icm42686.init();
        }

        delay(100);
    }

    return 0;
}
