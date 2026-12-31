// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <3ds/types.h>
#include <netinet/in.h>

#define WEB_PORT        80
#define WEB_HEADER_MAX  10

// The connection that is a WebSocket (the web viewer), or -1. It carries the
// same bytes as a connection of streaming.py: every send is one binary message,
// the borders between messages mean nothing.
extern int webSocketFd;

int webListen(u32 hostId); // the listening socket, or -1

// Takes one connection from the listening socket and answers it. Returns the
// connection if it became a WebSocket (only if !inUse), else -1.
int webAccept(int listenFd, u32 hostId, bool inUse, struct sockaddr_in *peer);

// The header of a message with len bytes; returns its size
u32 webHeader(u8 *out, u32 len);

// Reads up to len bytes of what the page sent. -1: closed, 0: nothing yet (a
// message without data for us)
s32 webRecv(int fd, u8 *buf, u32 len);
