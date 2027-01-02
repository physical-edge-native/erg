/*
 * ESP-NOW for the command messages (Issue #238): broadcast on one channel, no router. Received packets wait in a
 * queue for the control loop. Written with an AI assistant; not yet run on a board.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ergm.h"

#define RADIO_QUEUE 32

/* Starts Wi-Fi in station mode on `channel` (no connection) and ESP-NOW with the broadcast peer. */
bool radio_init(uint8_t channel);
/* Takes one received packet (at most ERGM_MAX bytes) into buf; returns its length, or 0 if none is waiting. */
size_t radio_take(uint8_t buf[ERGM_MAX]);
/* Broadcasts one packet; returns true if it was handed to the radio. */
bool radio_broadcast(const uint8_t *data, size_t len);
/* Packets dropped because the queue was full. */
uint32_t radio_overflows(void);
