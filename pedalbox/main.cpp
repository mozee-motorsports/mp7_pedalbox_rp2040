#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "hardware/adc.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "can.hpp"

namespace {

constexpr uint kPot0Pin = 26;
constexpr uint kPot1Pin = 27;
constexpr uint kReadyButton = 21;
constexpr uint kReadySource = 22;
constexpr uint kCanStandby = 19;
constexpr uint kStatusLed = 25;

constexpr uint16_t kFullScale = 4095;
constexpr int kAdcSamples = 100;
constexpr int kUpdateMs = 10;
constexpr double kMaxGap = 0.05 + 1e-12; // 5 percentage points, allowing rounding at equality.
constexpr double kRangeMargin = 0.02;  // Bench tolerance beyond each calibrated stop.

constexpr uint32_t kCalibrationMs = 10000;
constexpr uint32_t kPressPromptMs = 2000;
constexpr uint32_t kCaptureMs = 500;
constexpr int kMinCalibrationSamples = 20;
constexpr int kMaxCalibrationSpread = 10; // ADC counts within a held endpoint.
constexpr int kMinCalibrationSpan = 100;  // Bench check for appreciable sensor travel.

struct Calibration {
    int released;
    int pressed;
};

struct EndpointCapture {
    int count = 0;
    int sum = 0;
    int low = kFullScale;
    int high = 0;

    void add(int raw)
    {
        ++count;
        sum += raw;
        low = std::min(low, raw);
        high = std::max(high, raw);
    }

    bool stable() const
    {
        return count >= kMinCalibrationSamples && high - low <= kMaxCalibrationSpread;
    }

    int mean() const
    {
        return (sum + count / 2) / count;
    }
};

struct EndpointPair {
    EndpointCapture pot0;
    EndpointCapture pot1;

    void add(uint16_t raw0, uint16_t raw1)
    {
        pot0.add(raw0);
        pot1.add(raw1);
    }

    bool stable() const
    {
        return pot0.stable() && pot1.stable();
    }
};

EndpointPair rest_capture;
EndpointPair press_capture;
Calibration pot0_cal{};
Calibration pot1_cal{};
uint32_t calibration_start_ms = 0;
bool calibration_started = false;
bool calibration_ready = false;
bool calibration_saw_rail = false;
const char* calibration_error = nullptr;

enum class PedalState {
    WaitTerminal, Calibrating, CalibrationFailed, RangeFault, Disagreement,
    Active
};

struct PedalSample {
    uint32_t time_ms;
    uint32_t interval_us;
    uint16_t seq;
    uint16_t raw0;
    uint16_t raw1;
    double position0;
    double position1;
    double gap;
    uint16_t target;
    uint16_t output;
    PedalState state;
    unsigned seconds_left;
    uint32_t fault_samples;
    uint32_t tx_queue_errors;
};

// Retain the original moving average and EMA during normal pedal travel.
constexpr int kWindow = 10;
constexpr float kAlpha = 0.08f;
uint16_t history[kWindow]{};
int next_sample = 0;
uint32_t history_sum = 0;
float ema = 0.0f;

uint16_t sequence = 0;
uint32_t fault_samples = 0;
uint32_t tx_queue_errors = 0;
PedalSample latest_sample{};
bool sample_available = false;

uint16_t read_pot(uint input)
{
    adc_select_input(input);
    uint32_t sum = 0;
    for (int i = 0; i < kAdcSamples; ++i) {
        sum += adc_read();
    }
    return static_cast<uint16_t>(sum / kAdcSamples);
}

const char* finish_calibration()
{
    if (calibration_saw_rail) {
        return "A sensor reached an ADC rail. Check the wiring and power.";
    }
    if (!rest_capture.stable() || !press_capture.stable()) {
        return "Hold the pedal still at each stop until the next prompt.";
    }

    pot0_cal = {rest_capture.pot0.mean(), press_capture.pot0.mean()};
    pot1_cal = {rest_capture.pot1.mean(), press_capture.pot1.mean()};
    const int pot0_span = pot0_cal.pressed - pot0_cal.released;
    const int pot1_span = pot1_cal.pressed - pot1_cal.released;
    if (pot0_span < kMinCalibrationSpan ||
        (pot1_span > -kMinCalibrationSpan && pot1_span < kMinCalibrationSpan)) {
        return "Too little sensor travel or pot0 moved in the wrong direction.";
    }
    return nullptr;
}

bool update_calibration(PedalSample& sample)
{
    if (calibration_ready) {
        return true;
    }
    if (!calibration_started) {
        sample.state = PedalState::WaitTerminal;
        return false;
    }
    if (calibration_error != nullptr) {
        sample.state = PedalState::CalibrationFailed;
        return false;
    }

    const uint32_t elapsed = sample.time_ms - calibration_start_ms;
    if (elapsed >= kCalibrationMs) {
        calibration_error = finish_calibration();
        calibration_ready = calibration_error == nullptr;
        if (!calibration_ready) {
            sample.state = PedalState::CalibrationFailed;
        }
        return calibration_ready;
    }

    sample.state = PedalState::Calibrating;
    sample.seconds_left = (kCalibrationMs - elapsed + 999) / 1000;
    calibration_saw_rail |= sample.raw0 == 0 || sample.raw0 == kFullScale ||
                            sample.raw1 == 0 || sample.raw1 == kFullScale;
    // Use the last half-second of each hold to keep motion and isolated spikes
    // from defining the endpoints. The two channels are captured together.
    if (elapsed >= kPressPromptMs - kCaptureMs && elapsed < kPressPromptMs) {
        rest_capture.add(sample.raw0, sample.raw1);
    } else if (elapsed >= kCalibrationMs - kCaptureMs) {
        press_capture.add(sample.raw0, sample.raw1);
    }
    return false;
}

double normalize(uint16_t raw, Calibration cal)
{
    return static_cast<double>(static_cast<int>(raw) - cal.released) /
           (cal.pressed - cal.released);
}

bool in_range(uint16_t raw, double position)
{
    return raw > 0 && raw < kFullScale &&
           position >= -kRangeMargin && position <= 1.0 + kRangeMargin;
}

void reset_filter()
{
    std::fill_n(history, kWindow, 0);
    next_sample = 0;
    history_sum = 0;
    ema = 0.0f;
}

uint16_t smooth(uint16_t target)
{
    history_sum -= history[next_sample];
    history[next_sample] = target;
    history_sum += target;
    next_sample = (next_sample + 1) % kWindow;

    const uint32_t average = history_sum / kWindow;
    ema = kAlpha * average + (1.0f - kAlpha) * ema;
    return static_cast<uint16_t>(std::clamp(ema, 0.0f, static_cast<float>(kFullScale)));
}

void calculate_command(PedalSample& sample)
{
    // Each sample starts with target=0 and output=0. Only Active changes them.
    if (!update_calibration(sample)) {
        return;
    }

    sample.position0 = normalize(sample.raw0, pot0_cal);
    sample.position1 = normalize(sample.raw1, pot1_cal);
    sample.gap = std::fabs(sample.position0 - sample.position1);

    const bool ranges_ok = in_range(sample.raw0, sample.position0) &&
                           in_range(sample.raw1, sample.position1);
    if (!ranges_ok || sample.gap > kMaxGap) {
        sample.state = ranges_ok ? PedalState::Disagreement : PedalState::RangeFault;
        ++fault_samples;
        reset_filter();
        return;
    }

    const double average = (sample.position0 + sample.position1) / 2.0;
    sample.target = static_cast<uint16_t>(std::clamp(average, 0.0, 1.0) * kFullScale);
    sample.output = smooth(sample.target);
    sample.state = PedalState::Active;
}

bool pedal_tick(repeating_timer_t*)
{
    ready_timer_cb();
    gpio_xor_mask(1u << kStatusLed);

    static uint32_t previous_sample_us = 0;
    const absolute_time_t now = get_absolute_time();
    const uint32_t now_us = static_cast<uint32_t>(to_us_since_boot(now));
    PedalSample sample{};
    sample.time_ms = to_ms_since_boot(now);
    sample.interval_us = sample_available ? now_us - previous_sample_us : 0;
    previous_sample_us = now_us;
    sample.seq = sequence++;
    sample.raw0 = read_pot(0);
    sample.raw1 = read_pot(1);
    calculate_command(sample);

    // The existing can.cpp wrapper returns false for driver return code 0 (queued).
    if (can_tx_adc_taps(sample.output, sample.seq)) {
        ++tx_queue_errors;
    }
    sample.fault_samples = fault_samples;
    sample.tx_queue_errors = tx_queue_errors;
    latest_sample = sample;
    sample_available = true;
    return true;
}

const char* state_name(PedalState state)
{
    switch (state) {
        case PedalState::WaitTerminal: return "WAIT_TERMINAL";
        case PedalState::Calibrating: return "CALIBRATING";
        case PedalState::CalibrationFailed: return "CALIBRATION_FAILED";
        case PedalState::RangeFault: return "RANGE_FAULT";
        case PedalState::Disagreement: return "DISAGREE";
        case PedalState::Active: return "ACTIVE";
    }
    return "UNKNOWN";
}

void log_sample(const PedalSample& sample)
{
    std::printf("ms=%lu dt_us=%lu seq=%u Raw0=%u Raw1=%u state=%s",
                static_cast<unsigned long>(sample.time_ms),
                static_cast<unsigned long>(sample.interval_us), static_cast<unsigned>(sample.seq),
                static_cast<unsigned>(sample.raw0), static_cast<unsigned>(sample.raw1),
                state_name(sample.state));
    std::printf(" p0_pct=%.2f p1_pct=%.2f gap_pp=%.2f",
                100.0 * sample.position0, 100.0 * sample.position1, 100.0 * sample.gap);
    std::printf(" target=%u Final=%u out_pct=%.2f faults=%lu tx_queue_errors=%lu\n",
                static_cast<unsigned>(sample.target), static_cast<unsigned>(sample.output),
                100.0 * sample.output / kFullScale,
                static_cast<unsigned long>(sample.fault_samples),
                static_cast<unsigned long>(sample.tx_queue_errors));
}

} // namespace

int main()
{
    stdio_init_all();

    gpio_init(kReadyButton);
    gpio_set_dir(kReadyButton, GPIO_IN);
    gpio_init(kReadySource);
    gpio_set_dir(kReadySource, GPIO_OUT);
    gpio_put(kReadySource, 1);
    gpio_init(kCanStandby);
    gpio_set_dir(kCanStandby, GPIO_OUT);
    gpio_put(kCanStandby, 0);
    gpio_init(kStatusLed);
    gpio_set_dir(kStatusLed, GPIO_OUT);

    can_init();
    adc_init();
    adc_gpio_init(kPot0Pin);
    gpio_pull_down(kPot0Pin);
    adc_gpio_init(kPot1Pin);
    gpio_pull_up(kPot1Pin);

    throttle_watchdog_set();
    rtd_enable_heartbeat();
    repeating_timer_t timer;
    // The SDK uses a negative interval to schedule from the previous start time.
    if (!add_repeating_timer_ms(-kUpdateMs, pedal_tick, nullptr, &timer)) {
        while (true) {
            std::puts("ERROR: pedal sampling timer did not start");
            sleep_ms(1000);
        }
    }

    bool logged = false;
    bool countdown_started = false;
    bool calibration_reported = false;
    unsigned last_seconds = 0;
    PedalSample last_log{};
    while (true) {
        if (!countdown_started && stdio_usb_connected()) {
            std::puts("Calibrating");
            const uint32_t start_interrupt_state = save_and_disable_interrupts();
            calibration_start_ms = to_ms_since_boot(get_absolute_time());
            calibration_started = true;
            restore_interrupts(start_interrupt_state);
            countdown_started = true;
        }

        // Copy a coherent snapshot, then print with interrupts enabled.
        const uint32_t interrupt_state = save_and_disable_interrupts();
        const PedalSample sample = latest_sample;
        const bool available = sample_available;
        const bool ready = calibration_ready;
        const char* error = calibration_error;
        const Calibration endpoints0 = pot0_cal;
        const Calibration endpoints1 = pot1_cal;
        restore_interrupts(interrupt_state);

        const int terminal_key = getchar_timeout_us(0);
        const bool show_calibration = terminal_key == 'c' || terminal_key == 'C';
        if (sample.state == PedalState::Calibrating && sample.seconds_left != last_seconds) {
            const bool hold_released = sample.seconds_left > (kCalibrationMs - kPressPromptMs) / 1000;
            std::printf("%us left - %s\n", sample.seconds_left,
                        hold_released ? "keep pedal fully released" : "press fully and hold");
            last_seconds = sample.seconds_left;
        } else if (error != nullptr && (!calibration_reported || show_calibration)) {
            std::printf("CALIBRATION_FAILED. %s Reboot to retry.\n", error);
            calibration_reported = true;
        } else if (available && ready) {
            if (!calibration_reported || show_calibration) {
                std::printf("Calibration complete. Pot0 released=%d pressed=%d, "
                            "Pot1 released=%d pressed=%d.\n",
                            endpoints0.released, endpoints0.pressed, endpoints1.released, endpoints1.pressed);
                if (!calibration_reported) {
                    std::puts("Press C to show calibration again.");
                }
                calibration_reported = true;
            }
            if (!logged || sample.state != last_log.state ||
                sample.time_ms - last_log.time_ms >= 100) {
                log_sample(sample);
                last_log = sample;
                logged = true;
            }
        }
        sleep_ms(2);
    }
}
