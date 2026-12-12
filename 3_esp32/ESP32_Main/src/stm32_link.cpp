#include "stm32_link.h"

namespace {
constexpr size_t STM32_FEEDBACK_BYTE_BUDGET = 64;

// Reverse a wheel command for a motor channel mounted/wired opposite to chassis-forward
STM32WheelCmd applyChannelSign(const STM32WheelCmd &c, float sign) {
    if (sign >= 0.0f) return c;
    return STM32WheelCmd(-c.rpm, -c.vtrq_max, -c.vtrq_min, -c.vtrq_ff);
}

int16_t voltsToMillivoltsClamped(float volts) {
    if (isnan(volts) || isinf(volts)) return 0;
    float mv = volts * 1000.0f;
    if (mv > 30000.0f) return 30000;
    if (mv < -30000.0f) return -30000;
    return (int16_t)lroundf(mv);
}
}

STM32Channel::STM32Channel()
    : serial_(nullptr),
      rx_index_(0),
      sync_found_(false),
      m1_actual_rpm_(0.0f),
      m2_actual_rpm_(0.0f),
      status_flags_(0),
      calib_progress_(0),
      last_calib_tx_ms_(0),
      last_packet_ms_(0),
      valid_packet_count_(0),
      checksum_error_count_(0) {}

void STM32Channel::begin(HardwareSerial *serial, uint32_t baud, int rxPin, int txPin) {
    serial_ = serial;
    if (!serial_) return;
    serial_->setRxBufferSize(512);
    serial_->setTxBufferSize(512);
    serial_->begin(baud, SERIAL_8N1, rxPin, txPin);
}

void STM32Channel::sendPacket(uint8_t mode,
                              float param1,
                              float param2,
                              int16_t m1_vmin_mv,
                              int16_t m1_vmax_mv,
                              int16_t m1_vff_mv,
                              int16_t m2_vmin_mv,
                              int16_t m2_vmax_mv,
                              int16_t m2_vff_mv) {
    if (!serial_) return;

    // While this STM32 is calibrating, keep the link as quiet as possible: the
    // 400 Hz drive/disable stream is meaningless to it (ignored) and only adds UART
    // interrupts and parsing load. Reduce it to a 20 Hz keepalive (the STM32 aborts
    // calibration if the link is silent > 250 ms). ESTOP and every other command
    // (calibration start, save, ...) are never throttled.
    if (mode == STM32_CMD_DRIVE || mode == STM32_CMD_DISABLE ||
        mode == STM32_CMD_DISABLE_M1 || mode == STM32_CMD_DISABLE_M2) {
        if (isCalibActive()) {
            const uint32_t now_ms = millis();
            if ((uint32_t)(now_ms - last_calib_tx_ms_) < 50) return;
            last_calib_tx_ms_ = now_ms;
        }
    }

    // Non-blocking guard
    if (serial_->availableForWrite() < (int)sizeof(STM32MotorCommandPacket)) {
        return;
    }

    STM32MotorCommandPacket pkt;
    pkt.header[0] = STM32_CMD_SYNC_1;
    pkt.header[1] = STM32_CMD_SYNC_2;
    pkt.cmd_mode = mode;
    pkt.param1 = param1;
    pkt.param2 = param2;
    pkt.m1_vtrq_min_mv = m1_vmin_mv;
    pkt.m1_vtrq_max_mv = m1_vmax_mv;
    pkt.m1_vtrq_ff_mv  = m1_vff_mv;
    pkt.m2_vtrq_min_mv = m2_vmin_mv;
    pkt.m2_vtrq_max_mv = m2_vmax_mv;
    pkt.m2_vtrq_ff_mv  = m2_vff_mv;

    uint8_t chk = 0;
    const uint8_t *p = (const uint8_t *)&pkt;
    for (size_t i = 2; i < sizeof(pkt) - 1; i++) {
        chk ^= p[i];
    }
    pkt.checksum = chk;

    serial_->write((const uint8_t *)&pkt, sizeof(pkt));
}

void STM32Channel::sendDriveTorque(const STM32WheelCmd &m1, const STM32WheelCmd &m2) {
    sendPacket(STM32_CMD_DRIVE,
               m1.rpm,
               m2.rpm,
               voltsToMillivoltsClamped(m1.vtrq_min),
               voltsToMillivoltsClamped(m1.vtrq_max),
               voltsToMillivoltsClamped(m1.vtrq_ff),
               voltsToMillivoltsClamped(m2.vtrq_min),
               voltsToMillivoltsClamped(m2.vtrq_max),
               voltsToMillivoltsClamped(m2.vtrq_ff));
}

bool STM32Channel::update() {
    if (!serial_) return false;

    bool new_packet = false;
    size_t bytes_processed = 0;
    while (serial_->available() > 0 &&
           bytes_processed < STM32_FEEDBACK_BYTE_BUDGET) {
        uint8_t b = serial_->read();
        bytes_processed++;

        if (!sync_found_) {
            if (b == STM32_FEEDBACK_SYNC_1) {
                rx_buffer_[0] = STM32_FEEDBACK_SYNC_1;
                rx_index_ = 1;
            } else if (rx_index_ == 1 && b == STM32_FEEDBACK_SYNC_2) {
                rx_buffer_[1] = STM32_FEEDBACK_SYNC_2;
                rx_index_ = 2;
                sync_found_ = true;
            } else {
                rx_index_ = 0;
            }
        } else {
            rx_buffer_[rx_index_++] = b;

            // 13-Byte High-Speed 400 Hz Feedback Packet
            if (rx_index_ >= sizeof(STM32FeedbackPacket)) {
                sync_found_ = false;
                rx_index_ = 0;

                // Validate XOR checksum over payload bytes [2 .. 11]
                uint8_t expected_chk = rx_buffer_[sizeof(STM32FeedbackPacket) - 1];
                uint8_t computed_chk = 0;
                for (size_t i = 2; i < sizeof(STM32FeedbackPacket) - 1; i++) {
                    computed_chk ^= rx_buffer_[i];
                }

                if (computed_chk == expected_chk) {
                    const STM32FeedbackPacket *pkt = (const STM32FeedbackPacket *)rx_buffer_;
                    m1_actual_rpm_ = pkt->m1_actual_rpm;
                    m2_actual_rpm_ = pkt->m2_actual_rpm;
                    status_flags_  = pkt->status_flags;
                    calib_progress_= pkt->calib_progress;

                    valid_packet_count_++;
                    last_packet_ms_ = millis();
                    new_packet = true;
                } else {
                    checksum_error_count_++;
                    // Rescan buffered bytes [1..12] for a real 0xAA 0x55 header
                    for (size_t shift = 1; shift < sizeof(STM32FeedbackPacket); shift++) {
                        if (rx_buffer_[shift] == STM32_FEEDBACK_SYNC_1) {
                            if (shift + 1 < sizeof(STM32FeedbackPacket)) {
                                if (rx_buffer_[shift + 1] == STM32_FEEDBACK_SYNC_2) {
                                    size_t rem = sizeof(STM32FeedbackPacket) - shift;
                                    memmove(rx_buffer_, &rx_buffer_[shift], rem);
                                    rx_index_ = (uint8_t)rem;
                                    sync_found_ = true;
                                    break;
                                }
                            } else {
                                rx_buffer_[0] = STM32_FEEDBACK_SYNC_1;
                                rx_index_ = 1;
                                sync_found_ = false;
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
    return new_packet;
}

bool STM32Channel::isConnected() const {
    return (last_packet_ms_ > 0) && (millis() - last_packet_ms_ < 250);
}

// =============================================================================
// STM32 Dual Link Implementation
// =============================================================================
STM32DualLink::STM32DualLink()
    : serial_front_(STM32_1_UART_NUM),
      serial_rear_(STM32_2_UART_NUM) {}

void STM32DualLink::begin(uint32_t baud, int front_rx, int front_tx, int rear_rx, int rear_tx) {
    front_.begin(&serial_front_, baud, front_rx, front_tx);
    rear_.begin(&serial_rear_, baud, rear_rx, rear_tx);
}

int STM32DualLink::wheelChannel(int wheel, uint8_t map) {
    if (wheel < 0 || wheel > 3) return 0;
    bool rear = (wheel >= 2);
    bool swapped = (map & (rear ? WHEEL_MAP_REAR_SWAP : WHEEL_MAP_FRONT_SWAP)) != 0;
    int side = (wheel & 1) ^ (swapped ? 1 : 0); // 0 = M1, 1 = M2
    return (rear ? 2 : 0) + side;
}

float STM32DualLink::getWheelRPM(int wheel) const {
    uint8_t map = getWheelMap();
    int ch = wheelChannel(wheel, map);
    const STM32Channel &axle = channelAxle(ch);
    float raw = (ch & 1) ? axle.getM2RPM() : axle.getM1RPM();
    return (map & WHEEL_MAP_CH_REV(ch)) ? -raw : raw;
}

bool STM32DualLink::isWheelEnabled(int wheel) const {
    int ch = wheelChannel(wheel);
    return (ch & 1) ? channelAxle(ch).isM2Enabled() : channelAxle(ch).isM1Enabled();
}

bool STM32DualLink::isWheelFault(int wheel) const {
    int ch = wheelChannel(wheel);
    return (ch & 1) ? channelAxle(ch).isM2Fault() : channelAxle(ch).isM1Fault();
}

bool STM32DualLink::isWheelEncOk(int wheel) const {
    int ch = wheelChannel(wheel);
    return (ch & 1) ? channelAxle(ch).isEnc2Ok() : channelAxle(ch).isEnc1Ok();
}

void STM32DualLink::sendDrive(float fl_rpm, float fr_rpm, float rl_rpm, float rr_rpm) {
    sendDriveTorque(STM32WheelCmd(fl_rpm, -12.0f, 12.0f, 0.0f),
                    STM32WheelCmd(fr_rpm, -12.0f, 12.0f, 0.0f),
                    STM32WheelCmd(rl_rpm, -12.0f, 12.0f, 0.0f),
                    STM32WheelCmd(rr_rpm, -12.0f, 12.0f, 0.0f));
}

void STM32DualLink::sendDriveTorque(const STM32WheelCmd &fl,
                                    const STM32WheelCmd &fr,
                                    const STM32WheelCmd &rl,
                                    const STM32WheelCmd &rr) {
    const uint8_t map = getWheelMap();
    const STM32WheelCmd *wheel_cmds[4] = {&fl, &fr, &rl, &rr};
    STM32WheelCmd ch_cmds[4];
    for (int w = 0; w < 4; w++) {
        int ch = wheelChannel(w, map);
        ch_cmds[ch] = applyChannelSign(*wheel_cmds[w], (map & WHEEL_MAP_CH_REV(ch)) ? -1.0f : 1.0f);
    }
    front_.sendDriveTorque(ch_cmds[0], ch_cmds[1]);
    rear_.sendDriveTorque(ch_cmds[2], ch_cmds[3]);
}

void STM32DualLink::emergencyStop() {
    front_.emergencyStop();
    rear_.emergencyStop();
}

void STM32DualLink::enableDrivers() {
    front_.enableDrivers();
    rear_.enableDrivers();
}

void STM32DualLink::disableDrivers() {
    front_.disableDrivers();
    rear_.disableDrivers();
}

void STM32DualLink::disableWheel(uint8_t wheel_bit) {
    int wheel = -1;
    if (wheel_bit == WHEEL_BIT_FL) wheel = 0;
    else if (wheel_bit == WHEEL_BIT_FR) wheel = 1;
    else if (wheel_bit == WHEEL_BIT_RL) wheel = 2;
    else if (wheel_bit == WHEEL_BIT_RR) wheel = 3;
    if (wheel < 0) return;
    int ch = wheelChannel(wheel);
    STM32Channel &axle = (ch < 2) ? front_ : rear_;
    axle.disableMotor((ch & 1) ? 2 : 1);
}

void STM32DualLink::setPID(float kp, float ki) {
    front_.setPID(kp, ki);
    rear_.setPID(kp, ki);
}

void STM32DualLink::saveFlash() {
    front_.saveFlash();
    rear_.saveFlash();
}

void STM32DualLink::enterDFU(bool front, bool rear) {
    if (front) front_.enterDFU();
    if (rear)  rear_.enterDFU();
}

void STM32DualLink::startCalibration(uint8_t axle, int motor_id, float align_voltage) {
    if (axle == 0 || axle == 1) { // 0=both/front, 1=front
        front_.startCalibration(motor_id, align_voltage);
    }
    if (axle == 0 || axle == 2) { // 0=both/rear, 2=rear
        rear_.startCalibration(motor_id, align_voltage);
    }
}

void STM32DualLink::setEncoderMap(uint8_t axle, bool swapped) {
    if (axle == 1) front_.setEncoderMap(swapped);
    else if (axle == 2) rear_.setEncoderMap(swapped);
}

void STM32DualLink::startCalibrationAll(float v_fl, float v_fr, float v_rl, float v_rr) {
    front_.startCalibrationAll(v_fl, v_fr);
    rear_.startCalibrationAll(v_rl, v_rr);
}

bool STM32DualLink::update() {
    bool f_ok = front_.update();
    bool r_ok = rear_.update();
    return f_ok || r_ok;
}
