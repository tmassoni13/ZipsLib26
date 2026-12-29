/*
    PiLink.hpp

    Declares the Pi serial link configuration and public communication helpers
    for OTOS pose data, distance sensor measurements, and calibration.
*/

#pragma once

#include <cstddef>
#include <cstdint>

namespace comm {

// Simple Pi -> V5 serial protocol (USB stdin via PROS COBS stream "sin"):
// [0] 0xAA
// [1] 0x55
// [2] payload length (N)
// [3..3+N-1] payload bytes
// [3+N] CRC8 over length + payload (poly 0x07, init 0x00)
struct PiLinkConfig {
  // port/baudrate retained for compatibility; USB stdin ignores these.
  std::uint8_t port;
  std::int32_t baudrate;
  std::uint8_t max_payload;
};

/**
 * @brief Starts the Pi serial link receive task.
 *
 * @param config Serial protocol configuration.
 */
void startPiLink(const PiLinkConfig& config);

/**
 * @brief Enables or disables incoming OTOS pose updates.
 *
 * Distance sensor updates remain active regardless of this setting.
 *
 * @param enabled True to accept pose updates, false to ignore them.
 */
void setPiLinkEnabled(bool enabled);

/**
 * @brief Checks whether incoming OTOS pose updates are enabled.
 *
 * @return True when pose updates are enabled.
 */
bool isPiLinkEnabled();

/**
 * @brief Requests an OTOS calibration from the Pi and waits for a response.
 *
 * @param timeout_ms Maximum time to wait for the response, in milliseconds.
 * @return True if calibration succeeds before timeout.
 */
bool requestOtosCalibrate(std::uint32_t timeout_ms = 5000);

/**
 * @brief Copies the most recent Pi payload into an ASCII buffer.
 *
 * @param out Destination buffer.
 * @param out_size Size of the destination buffer.
 * @param out_count Optional pointer that receives the total received message count.
 * @return True if a message was available and copied.
 */
bool getLastPiMessage(char* out, std::size_t out_size, std::uint32_t* out_count);

/**
 * @brief Returns the latest distance sensor measurement in millimeters.
 *
 * @param channel Multiplexer channel (4, 5, or 6).
 * @return Distance in millimeters, or -1 if invalid, unavailable, or stale.
 */
std::int32_t getPiDistance(std::uint8_t channel);

/**
 * @brief Returns the latest distance sensor measurement in inches.
 *
 * @param channel Multiplexer channel (4, 5, or 6).
 * @return Distance in inches, or -1.0 if invalid, unavailable, or stale.
 */
double getPiDistanceInches(std::uint8_t channel);

/**
 * @brief Returns the rear distance from the robot center, as shown on the brain.
 * @return Distance in inches, or -1.0 if invalid, unavailable, or stale.
 */
double getBackDistanceInches();

/**
 * @brief Checks whether a distance sensor has a valid, recent measurement.
 *
 * Measurements expire after 250 milliseconds without a new distance packet.
 *
 * @param channel Multiplexer channel (4, 5, or 6).
 * @return True if the distance measurement is valid.
 */
bool isPiDistanceValid(std::uint8_t channel);

}  // namespace comm
