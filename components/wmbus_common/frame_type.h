/******************************************************************************
 * frame_type.h - M-Bus and wireless M-Bus frame type definitions
 *
 * Defines the common FrameType enumeration used by Frame and Telegram.
 *
 * Supported frame types:
 *   MBUS_ACK     - Wired M-Bus acknowledgement
 *   MBUS_SHORT   - Wired M-Bus short frame
 *   MBUS_LONG    - Wired M-Bus long frame
 *   WMBUS_C1A    - Wireless M-Bus mode C1, format A
 *   WMBUS_C1B    - Wireless M-Bus mode C1, format B
 *   WMBUS_T1A    - Wireless M-Bus mode T1, format A
 *
 * Helper functions:
 *   toString()              - Full frame type name
 *   toString_SubType()      - Frame subtype without protocol prefix
 *   toString_LinkMode()     - Short link mode identifier (MB, C1, T1)
 *   toString_ProtocolType() - Protocol identifier
 *   is_wmbus()              - Check for wireless M-Bus frame types
 *   is_mbus()               - Check for wired M-Bus frame types
 *
 * This header is independent of Frame and Telegram to avoid circular
 * dependencies between their declarations.
 *
 *****************************************************************************/

#pragma once
#include <cstdint>

//*****************************************************************************
namespace wmbus {
/******************************************************************************
 * Identifies the protocol and format of a received frame.
 */
enum class FrameType : uint8_t
{
    Unknown = 0,

    // Wired M-Bus (EN 13757-2/3)
    MBUS_ACK,
    MBUS_SHORT,
    MBUS_LONG,

    // Wireless M-Bus (EN 13757-4)
    WMBUS_C1A,
    WMBUS_C1B,
    WMBUS_T1A
};

const char* toString(FrameType frame_type);
const char* toString_SubType(FrameType frame_type);
const char* toString_LinkMode(FrameType frame_type);
const char* toString_ProtocolType(FrameType frame_type);

bool is_wmbus(FrameType frame_type);
bool is_mbus(FrameType frame_type);

//*****************************************************************************
}  // namespace wmbus {
//*****************************************************************************
