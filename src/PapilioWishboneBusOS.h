#ifndef PAPILIO_WISHBONE_BUS_OS_H
#define PAPILIO_WISHBONE_BUS_OS_H

#ifdef ENABLE_PAPILIO_OS

/**
 * @brief Papilio OS commands for the Wishbone bus (module "wb")
 *
 *   wb read  <addr> [width]            read 8, 16, 24 or 32 bits (default 8)
 *   wb write <addr> <value> [width]    write 8, 16, 24 or 32 bits (default 8)
 *   wb dump  <addr> <count> [width]    burst read count words (1-256), hex table
 *   wb ready                           is the bus initialised
 *
 * Addresses and values take decimal or 0x hex. This library's bus functions use 16-bit
 * addresses (slot and extended tiers, 0x0000-0xFFFF); larger addresses are refused.
 *
 * Registered automatically by wishboneInit() when ENABLE_PAPILIO_OS is a build flag.
 */
void papilioWishboneBusOSRegister();

#endif  // ENABLE_PAPILIO_OS

#endif  // PAPILIO_WISHBONE_BUS_OS_H
