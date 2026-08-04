// Robotiq 2F-85 Gripper Interface using Modbus RTU
// Copyright 2024

#ifndef ROBOTIQ_GRIPPER_H
#define ROBOTIQ_GRIPPER_H

#include <modbus/modbus.h>
#include <atomic>
#include <string>
#include <thread>
#include <chrono>
#include <mutex>

namespace robotiq {

class Robotiq2F85 {
private:
    modbus_t *mb_;
    int slave_address_;
    std::string serial_port_;
    int baud_rate_;
    std::atomic<uint8_t> current_position_{0};
    std::atomic<uint8_t> current_status_{0};
    bool connected_{false};
    std::mutex modbus_mutex_;  // Protect Modbus RTU bus (half-duplex communication)

    // Modbus register addresses
    static constexpr int ACTION_REQUEST_REG = 0x03E8;  // 1000
    static constexpr int GRIPPER_STATUS_REG = 0x07D0;  // 2000
    
public:
    struct GripperState {
        uint8_t position;      // 0-255 (0=open, 255=closed)
        uint8_t current;       // Current in 0.1*mA
        uint8_t status;        // Status byte
        bool is_moving;
        bool object_detected;
        double width_meters;   // Approximate width in meters
    };

    Robotiq2F85(const std::string& serial_port, int baud_rate = 115200, 
                int slave_address = 0x09) 
        : slave_address_(slave_address), serial_port_(serial_port), baud_rate_(baud_rate) {
        
        mb_ = modbus_new_rtu(serial_port.c_str(), baud_rate, 'N', 8, 1);
        if (mb_ == nullptr) {
            throw std::runtime_error("Failed to create Modbus RTU context");
        }
        
        // Set response timeout (seconds, microseconds)
        // Robotiq grippers can be slow to respond, especially on first commands
        modbus_set_response_timeout(mb_, 1, 0);  // 1 second timeout
        
        // Set byte timeout for reading
        modbus_set_byte_timeout(mb_, 1, 0);  // 1 second timeout
        
        // Enable debug mode (optional, comment out if too verbose)
        // modbus_set_debug(mb_, TRUE);
        
        // Set RS485 mode if needed (some USB-to-RS485 adapters need this)
        #ifdef MODBUS_RTU_RS485
        modbus_rtu_set_serial_mode(mb_, MODBUS_RTU_RS485);
        modbus_rtu_set_rts(mb_, MODBUS_RTU_RTS_DOWN);
        #endif
        
        modbus_set_slave(mb_, slave_address_);
        
        if (modbus_connect(mb_) == -1) {
            std::string error = "Failed to connect to Robotiq gripper on " + 
                              serial_port + ": " + modbus_strerror(errno);
            modbus_free(mb_);
            throw std::runtime_error(error);
        }
        
        connected_ = true;
        
        // Give the connection time to stabilize before any commands
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    ~Robotiq2F85() {
        if (mb_) {
            modbus_close(mb_);
            modbus_free(mb_);
        }
    }

    // Check connection status by attempting a read
    bool checkConnection() {
        if (!mb_ || !connected_) {
            return false;
        }
        
        uint16_t registers[3];
        {
            std::lock_guard<std::mutex> lock(modbus_mutex_);
            int result = modbus_read_registers(mb_, GRIPPER_STATUS_REG, 3, registers);
            if (result == -1) {
                // Connection may be lost
                connected_ = false;
                return false;
            }
        }
        return true;
    }

    // Reconnect to the gripper
    bool reconnect() {
        std::lock_guard<std::mutex> lock(modbus_mutex_);
        
        // Close existing connection if any
        if (mb_) {
            modbus_close(mb_);
            modbus_free(mb_);
            mb_ = nullptr;
        }
        
        connected_ = false;
        
        // Create new Modbus context
        mb_ = modbus_new_rtu(serial_port_.c_str(), baud_rate_, 'N', 8, 1);
        if (mb_ == nullptr) {
            std::cout << "[Robotiq2F85] Failed to create Modbus RTU context for reconnect" << std::endl;
            return false;
        }
        
        // Set timeouts
        modbus_set_response_timeout(mb_, 1, 0);
        modbus_set_byte_timeout(mb_, 1, 0);
        
        // Set RS485 mode if needed
        #ifdef MODBUS_RTU_RS485
        modbus_rtu_set_serial_mode(mb_, MODBUS_RTU_RS485);
        modbus_rtu_set_rts(mb_, MODBUS_RTU_RTS_DOWN);
        #endif
        
        modbus_set_slave(mb_, slave_address_);
        
        // Attempt to connect
        if (modbus_connect(mb_) == -1) {
            std::cout << "[Robotiq2F85] Reconnect failed: " << modbus_strerror(errno) << std::endl;
            modbus_free(mb_);
            mb_ = nullptr;
            return false;
        }
        
        connected_ = true;
        
        // Give the connection time to stabilize
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        std::cout << "[Robotiq2F85] Successfully reconnected to gripper" << std::endl;
        return true;
    }

    // Activate the gripper
    bool activate() {
        if (!connected_) {
            std::cout << "[Robotiq2F85] Not connected, cannot activate!" << std::endl;
            return false;
        }
        
        std::cout << "[Robotiq2F85] Starting activation sequence..." << std::endl;
        
        // Step 1: Reset/Clear activation (rACT = 0)
        uint16_t clear_data[3];
        clear_data[0] = 0x0000;  // rACT = 0 (reset)
        clear_data[1] = 0x0000;
        clear_data[2] = 0x0000;
        
        // Retry the reset command up to 3 times
        bool reset_success = false;
        for (int retry = 0; retry < 3; retry++) {
            if (retry > 0) {
                std::cout << "[Robotiq2F85] Retrying RESET command (attempt " 
                          << (retry + 1) << "/3)..." << std::endl;
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
            
            {
                std::lock_guard<std::mutex> lock(modbus_mutex_);
                if (modbus_write_registers(mb_, ACTION_REQUEST_REG, 3, clear_data) != -1) {
                    reset_success = true;
                    std::cout << "[Robotiq2F85] Reset command sent successfully" << std::endl;
                    break;
                } else {
                    std::cout << "[Robotiq2F85] Failed to write RESET activation: "
                              << modbus_strerror(errno) << " (errno: " << errno << ")" << std::endl;
                }
            }
        }
        
        if (!reset_success) {
            std::cout << "[Robotiq2F85] Failed to reset gripper after 3 attempts" << std::endl;
            return false;
        }
        
        // Wait for reset to complete
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        // Step 2: Send activation command (rACT = 1)
        uint16_t data[3];
        data[0] = 0x0100;  // rACT = 1 (activate)
        data[1] = 0x0000;
        data[2] = 0x0000;
        
        // Retry the activation command up to 3 times
        bool activate_success = false;
        for (int retry = 0; retry < 3; retry++) {
            if (retry > 0) {
                std::cout << "[Robotiq2F85] Retrying ACTIVATE command (attempt " 
                          << (retry + 1) << "/3)..." << std::endl;
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
            
            {
                std::lock_guard<std::mutex> lock(modbus_mutex_);
                if (modbus_write_registers(mb_, ACTION_REQUEST_REG, 3, data) != -1) {
                    activate_success = true;
                    std::cout << "[Robotiq2F85] Activate command sent successfully" << std::endl;
                    break;
                } else {
                    std::cout << "[Robotiq2F85] Failed to write ACTIVATE command: "
                              << modbus_strerror(errno) << " (errno: " << errno << ")" << std::endl;
                }
            }
        }
        
        if (!activate_success) {
            std::cout << "[Robotiq2F85] Failed to activate gripper after 3 attempts" << std::endl;
            return false;
        }
        
        // Step 3: Wait and verify activation status
        // Poll for up to 5 seconds for gSTA to become 0x03 (activated)
        std::cout << "[Robotiq2F85] Waiting for activation to complete..." << std::endl;
        for (int attempt = 0; attempt < 50; attempt++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            
            uint16_t registers[3];
            bool read_success = false;
            {
                std::lock_guard<std::mutex> lock(modbus_mutex_);
                read_success = (modbus_read_registers(mb_, GRIPPER_STATUS_REG, 3, registers) != -1);
            }
            
            if (read_success) {
                uint8_t status = (registers[0] >> 8) & 0xFF;
                uint8_t gSTA = (status >> 4) & 0x03;  // Extract gSTA bits (4-5)
                
                // gSTA values:
                // 0x00 = Reset (not activated)
                // 0x01 = Activation in progress
                // 0x03 = Activation complete
                if (gSTA == 0x03) {
                    current_status_ = status;
                    std::cout << "[Robotiq2F85] Activation complete! (gSTA=0x03)" << std::endl;
                    return true;  // Successfully activated!
                } else if (gSTA == 0x01) {
                    if (attempt % 10 == 0) {  // Print every second
                        std::cout << "[Robotiq2F85] Activation in progress (gSTA=0x01)..." << std::endl;
                    }
                }
            } else {
                std::cout << "[Robotiq2F85] Failed to read activation status: "
                          << modbus_strerror(errno) << std::endl;
            }
        }
        
        // Timeout: activation failed
        std::cout << "[Robotiq2F85] Activation timeout: did not reach activated state (gSTA=0x03) after 5s" << std::endl;
        return false;
    }

    // Move to position (0-255, 0=fully open 85mm, 255=fully closed)
    bool moveTo(uint8_t position, uint8_t speed = 255, uint8_t force = 255) {
        if (!connected_) {
            std::cout << "[Robotiq2F85] Not connected, attempting reconnect..." << std::endl;
            if (!reconnect()) {
                std::cout << "[Robotiq2F85] Reconnect failed, cannot move!" << std::endl;
                return false;
            }
        }
        
        // According to Robotiq 2F-85 manual, the 6 bytes should be:
        // Byte 0: 0x09 (rACT=1, rGTO=1)
        // Byte 1: 0x00 (reserved)
        // Byte 2: 0x00 (reserved)
        // Byte 3: Position (0x00=open, 0xFF=close)
        // Byte 4: Speed (0x00=slow, 0xFF=fast)
        // Byte 5: Force (0x00=min, 0xFF=max)
        uint16_t data[3];
        data[0] = 0x0900;  // Byte 0-1: [09, 00] - rACT=1, rGTO=1
        data[1] = 0x0000 | position;  // Byte 2-3: [00, position] - reserved + position
        data[2] = (speed << 8) | force;  // Byte 4-5: [speed, force]

        bool write_success = false;
        {
            std::lock_guard<std::mutex> lock(modbus_mutex_);
            write_success = (modbus_write_registers(mb_, ACTION_REQUEST_REG, 3, data) != -1);
        }
        
        if (!write_success) {
            std::cout << "[Robotiq2F85] moveTo: modbus_write_registers failed: "
                      << modbus_strerror(errno) << std::endl;
            // Mark as disconnected and try reconnect
            connected_ = false;
            if (reconnect()) {
                // Retry once after reconnection
                {
                    std::lock_guard<std::mutex> lock(modbus_mutex_);
                    write_success = (modbus_write_registers(mb_, ACTION_REQUEST_REG, 3, data) != -1);
                }
                if (!write_success) {
                    std::cout << "[Robotiq2F85] moveTo: retry after reconnect also failed" << std::endl;
                    return false;
                }
            } else {
                return false;
            }
        }
        
        current_position_ = position;
        
        // Read back the status to verify command was received
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        uint16_t status_regs[3];
        bool read_success = false;
        {
            std::lock_guard<std::mutex> lock(modbus_mutex_);
            read_success = (modbus_read_registers(mb_, GRIPPER_STATUS_REG, 3, status_regs) != -1);
        }
        
        if (read_success) {
            // Parse status from high byte of register 0 (Byte 0)
            uint8_t status_byte = (status_regs[0] >> 8) & 0xFF;
            current_status_ = status_byte;
        }
        
        // CRITICAL: Add delay after sending command to allow Modbus RTU bus to process
        // Without this delay, rapid successive commands will cause:
        // - "Resource temporarily unavailable"
        // - "Invalid CRC" 
        // - "Response not from requested slave"
        // Robotiq grippers need ~50ms to process a command on the Modbus bus
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        
        return true;
    }

    // Read gripper state
    GripperState readState() {
        GripperState state;
        state.position = 0;
        state.current = 0;
        state.status = 0;
        state.is_moving = false;
        state.object_detected = false;
        state.width_meters = 0.085;  // Default open
        
        // Try to reconnect if disconnected
        if (!connected_) {
            if (!reconnect()) {
                return state;  // Return default state if reconnect fails
            }
        }
        
        uint16_t registers[3];
        bool read_success = false;
        {
            std::lock_guard<std::mutex> lock(modbus_mutex_);
            read_success = (modbus_read_registers(mb_, GRIPPER_STATUS_REG, 3, registers) != -1);
        }
        
        if (!read_success) {
            // Read failed, mark as disconnected and try reconnect
            connected_ = false;
            std::cout << "[Robotiq2F85] readState failed, connection lost. Attempting reconnect..." << std::endl;
            if (reconnect()) {
                // Retry once after reconnection
                {
                    std::lock_guard<std::mutex> lock(modbus_mutex_);
                    read_success = (modbus_read_registers(mb_, GRIPPER_STATUS_REG, 3, registers) != -1);
                }
                if (!read_success) {
                    return state;  // Still failed after reconnect
                }
            } else {
                return state;  // Reconnect failed
            }
        }
        
        if (read_success) {
            // According to Robotiq manual, status registers starting at 0x07D0:
            // Byte 0: gFLT(2) | gSTA(2) | gOBJ(2) | Reserved(1) | gACT(1)
            // Byte 1: gGTO(1) | Reserved(7)
            // Byte 2: Reserved
            // Byte 3: gPO (actual position 0-255)
            // Byte 4: gPR (requested position echo)
            // Byte 5: gCU (current)
            
            // In libmodbus, registers are in network byte order (big-endian)
            // So register[0] = [Byte0][Byte1], we need high byte
            state.status = (registers[0] >> 8) & 0xFF;  // Byte 0
            state.position = registers[1] & 0xFF;  // Byte 3 (low byte of register 1)
            state.current = (registers[2] >> 8) & 0xFF;  // Byte 4 (high byte of register 2)
            
            // Parse status bits from Byte 0
            uint8_t gACT = state.status & 0x01;
            uint8_t gGTO = (state.status >> 3) & 0x01;
            uint8_t gOBJ = (state.status >> 6) & 0x03;
            uint8_t gSTA = (state.status >> 4) & 0x03;
            
            state.is_moving = (gOBJ == 0x00);  // 0x00 = fingers in motion
            state.object_detected = (gOBJ == 0x01 || gOBJ == 0x02);  // 0x01/0x02 = contact detected
            
            // Convert position (0-255) to width in meters
            // Robotiq 2F-85: 0 = 85mm (0.085m), 255 = 0mm (0.0m)
            state.width_meters = 0.085 * (1.0 - state.current / 255.0);
            
            current_position_ = state.position;
            current_status_ = state.status;
            // std::cout << (int)current_position_ << "  " << (int)current_status_ << "  " << (int)state.current << std::endl;
        }
        
        return state;
    }

    // Convenience: open gripper (move to 0)
    bool open(uint8_t speed = 255) {
        return moveTo(0, speed, 255);
    }

    // Convenience: close gripper (move to 255)
    bool close(uint8_t speed = 255, uint8_t force = 255) {
        return moveTo(255, speed, force);
    }

    // Stop gripper motion
    bool stop() {
        if (!connected_) {
            if (!reconnect()) {
                return false;
            }
        }
        
        uint16_t data[3];
        data[0] = 0x0100;  // rACT=1, rGTO=0 (stop)
        data[1] = 0x0000;
        data[2] = 0x0000;
        
        bool write_success = false;
        {
            std::lock_guard<std::mutex> lock(modbus_mutex_);
            write_success = (modbus_write_registers(mb_, ACTION_REQUEST_REG, 3, data) != -1);
        }
        
        if (!write_success) {
            connected_ = false;
            if (reconnect()) {
                {
                    std::lock_guard<std::mutex> lock(modbus_mutex_);
                    write_success = (modbus_write_registers(mb_, ACTION_REQUEST_REG, 3, data) != -1);
                }
            }
        }
        
        return write_success;
    }

    uint8_t getCurrentPosition() const {
        return current_position_;
    }

    bool isConnected() const {
        return connected_;
    }
};

} // namespace robotiq

#endif // ROBOTIQ_GRIPPER_H

