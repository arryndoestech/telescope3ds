// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

/*
*   The web viewer: a small HTTP server for one page (web/index.html, compressed
*   and built in), and the server side of WebSocket (RFC 6455), which is the only
*   connection to us that a browser can keep open in both directions.
*
*   Browsers let any web page open a WebSocket to any address. So that no other
*   page can watch or control the console, only our own page may (Origin), and
*   only under the console's address (Host: else a page could point its own name
*   to our address).
*/

#include <3ds.h>
#include <arpa/inet.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include "minisoc.h"
#include "page.h" // made from web/index.html: webPage[]
#include "web.h"

int webSocketFd = -1;

static u32 dataLeft; // of the message being read
static u32 maskPos;
static u8 mask[4];

static bool sendRaw(int fd, const void *buf, u32 len)
{
    const u8 *p = (const u8 *)buf;
    while(len > 0)
    {
        struct pollfd pfd = { .fd = fd, .events = POLLOUT, .revents = 0 };
        if(socPoll(&pfd, 1, 2000) <= 0 || !(pfd.revents & POLLOUT))
            return false;
        ssize_t r = socSend(fd, p, len > 0x1000 ? 0x1000 : len, 0);
        if(r <= 0)
            return false;
        p += r;
        len -= (u32)r;
    }
    return true;
}

static bool recvRaw(int fd, u8 *p, u32 len)
{
    while(len > 0)
    {
        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        if(socPoll(&pfd, 1, 2000) <= 0)
            return false;
        ssize_t r = socRecv(fd, p, len, 0);
        if(r <= 0)
            return false;
        p += r;
        len -= (u32)r;
    }
    return true;
}

// ----------------------------------------------------------------------
// The answer to Sec-WebSocket-Key: base64(sha1(key + a fixed text))

static inline u32 rol(u32 v, u32 n)
{
    return v << n | v >> (32 - n);
}

static void sha1(const u8 *data, u32 len, u8 *out) // len <= 119: at most two blocks
{
    u32 h[5] = { 0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0 };
    u8 block[128] = { 0 };
    u32 total = len < 56 ? 64 : 128;
    memcpy(block, data, len);
    block[len] = 0x80;
    block[total - 2] = (u8)(len * 8 >> 8);
    block[total - 1] = (u8)(len * 8);
    for(u32 at = 0; at < total; at += 64)
    {
        u32 w[80];
        for(u32 i = 0; i < 16; i++)
            w[i] = (u32)block[at + 4 * i] << 24 | (u32)block[at + 4 * i + 1] << 16 | (u32)block[at + 4 * i + 2] << 8 | block[at + 4 * i + 3];
        for(u32 i = 16; i < 80; i++)
            w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        u32 a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for(u32 i = 0; i < 80; i++)
        {
            u32 f, k;
            if(i < 20)      { f = (b & c) | (~b & d);          k = 0x5A827999; }
            else if(i < 40) { f = b ^ c ^ d;                   k = 0x6ED9EBA1; }
            else if(i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
            else            { f = b ^ c ^ d;                   k = 0xCA62C1D6; }
            u32 t = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = t;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    }
    for(u32 i = 0; i < 20; i++)
        out[i] = (u8)(h[i / 4] >> (24 - 8 * (i % 4)));
}

static void base64(const u8 *in, u32 len, char *out)
{
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for(u32 i = 0; i < len; i += 3)
    {
        u32 v = (u32)in[i] << 16 | (i + 1 < len ? (u32)in[i + 1] << 8 : 0) | (i + 2 < len ? in[i + 2] : 0);
        *out++ = digits[v >> 18];
        *out++ = digits[v >> 12 & 63];
        *out++ = i + 1 < len ? digits[v >> 6 & 63] : '=';
        *out++ = i + 2 < len ? digits[v & 63] : '=';
    }
    *out = 0;
}

// ----------------------------------------------------------------------
// HTTP

// The value of a header line, without spaces around it. Empty: not there
static void headerValue(const char *request, const char *name, char *out, u32 size)
{
    u32 n = strlen(name);
    out[0] = 0;
    for(const char *line = strstr(request, "\r\n"); line != NULL; line = strstr(line, "\r\n"))
    {
        line += 2;
        if(strncasecmp(line, name, n) != 0 || line[n] != ':')
            continue;
        const char *v = line + n + 1, *end = strstr(v, "\r\n");
        while(*v == ' ')
            v++;
        while(end != NULL && end > v && end[-1] == ' ')
            end--;
        if(end != NULL && (u32)(end - v) < size)
        {
            memcpy(out, v, (u32)(end - v));
            out[end - v] = 0;
        }
        return;
    }
}

static void answer(int fd, const char *status)
{
    char text[160];
    int n = snprintf(text, sizeof(text), "HTTP/1.1 %s\r\nContent-Length: 0\r\nConnection: close\r\n\r\n", status);
    sendRaw(fd, text, (u32)n);
}

static void sendPage(int fd, bool body)
{
    char text[400];
    int n = snprintf(text, sizeof(text), "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
        "Content-Encoding: gzip\r\nContent-Length: %u\r\nCache-Control: no-store\r\n"
        "X-Frame-Options: DENY\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n", (unsigned)sizeof(webPage));
    if(sendRaw(fd, text, (u32)n) && body)
        sendRaw(fd, webPage, sizeof(webPage));
}

// Returns true if the connection is a WebSocket now
static bool request(int fd, u32 hostId, bool inUse)
{
    static char text[2048];
    u32 n = 0;
    text[0] = 0;
    // Browsers also open connections in advance and send nothing: don't wait long,
    // least of all while somebody watches
    for(u32 wait = inUse ? 50 : 300; strstr(text, "\r\n\r\n") == NULL; wait = inUse ? 200 : 1000)
    {
        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        if(n >= sizeof(text) - 1 || socPoll(&pfd, 1, (int)wait) <= 0)
            return false;
        ssize_t r = socRecv(fd, text + n, sizeof(text) - 1 - n, 0);
        if(r <= 0)
            return false;
        n += (u32)r;
        text[n] = 0;
    }

    char host[64], value[80], own[32];
    struct in_addr addr = { .s_addr = hostId };
    snprintf(own, sizeof(own), "%s", inet_ntoa(addr));
    headerValue(text, "Host", host, sizeof(host));
    if(strcmp(host, own) != 0)
    {
        answer(fd, "403 Forbidden");
        return false;
    }
    // The page itself looks whether it is /expert, and then shows more settings
    static const char *const pages[] = { "GET / ", "HEAD / ", "GET /expert ", "HEAD /expert ", "GET /expert/ ", "HEAD /expert/ " };
    for(u32 i = 0; i < sizeof(pages) / sizeof(pages[0]); i++)
        if(strncmp(text, pages[i], strlen(pages[i])) == 0)
        {
            sendPage(fd, text[0] == 'G');
            return false;
        }
    if(strncmp(text, "GET /stream ", 12) != 0)
    {
        answer(fd, "404 Not Found");
        return false;
    }

    headerValue(text, "Origin", value, sizeof(value));
    if(strncmp(value, "http://", 7) != 0 || strcmp(value + 7, own) != 0)
    {
        answer(fd, "403 Forbidden");
        return false;
    }
    headerValue(text, "Sec-WebSocket-Key", value, sizeof(value));
    if(strlen(value) != 24)
    {
        answer(fd, "400 Bad Request");
        return false;
    }
    if(inUse)
    {
        answer(fd, "503 Service Unavailable");
        return false;
    }
    char key[64], accept[32];
    u8 hash[20];
    int len = snprintf(key, sizeof(key), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", value);
    sha1((const u8 *)key, (u32)len, hash);
    base64(hash, sizeof(hash), accept);
    char reply[200];
    len = snprintf(reply, sizeof(reply), "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
        "Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", accept);
    return sendRaw(fd, reply, (u32)len);
}

int webListen(u32 hostId)
{
    int fd = socSocket(AF_INET, SOCK_STREAM, 0);
    if(fd < 0)
        return -1;
    u32 sndbuf = 16 * 1024; // as for port 4957, see listenSndbuf
    socSetsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    struct sockaddr_in addr = { 0 };
    addr.sin_family = AF_INET;
    addr.sin_port = htons(WEB_PORT);
    addr.sin_addr.s_addr = hostId;
    if(socBind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0 || socListen(fd, 4) != 0)
    {
        socClose(fd);
        return -1;
    }
    return fd;
}

int webAccept(int listenFd, u32 hostId, bool inUse, struct sockaddr_in *peer)
{
    socklen_t peerLen = sizeof(*peer);
    int fd = socAccept(listenFd, (struct sockaddr *)peer, &peerLen);
    if(fd < 0)
        return -1;
    if(request(fd, hostId, inUse))
    {
        dataLeft = 0;
        webSocketFd = fd;
        return fd;
    }
    socClose(fd);
    return -1;
}

// ----------------------------------------------------------------------
// WebSocket messages

u32 webHeader(u8 *out, u32 len)
{
    out[0] = 0x82; // complete, binary
    if(len < 126)
    {
        out[1] = (u8)len;
        return 2;
    }
    if(len < 0x10000)
    {
        out[1] = 126;
        out[2] = (u8)(len >> 8);
        out[3] = (u8)len;
        return 4;
    }
    out[1] = 127;
    memset(out + 2, 0, 4);
    for(u32 i = 0; i < 4; i++)
        out[6 + i] = (u8)(len >> (24 - 8 * i));
    return 10;
}

s32 webRecv(int fd, u8 *buf, u32 len)
{
    if(dataLeft == 0)
    {
        u8 h[8];
        if(!recvRaw(fd, h, 6)) // what a browser sends is always masked: 2 bytes, (length), mask
            return -1;
        u32 op = h[0] & 0xF, size = h[1] & 0x7F;
        if(!(h[1] & 0x80) || size == 127 || op == 8)
            return -1; // not allowed, far too long, or closed
        if(size == 126)
        {
            size = (u32)h[2] << 8 | h[3];
            if(!recvRaw(fd, h + 6, 2))
                return -1;
            memcpy(mask, h + 4, 4);
        }
        else
            memcpy(mask, h + 2, 4);
        maskPos = 0;
        if(op >= 8) // ping (no browser sends one by itself) or pong
        {
            u8 rest[125];
            return size <= sizeof(rest) && recvRaw(fd, rest, size) ? 0 : -1;
        }
        dataLeft = size;
        if(size == 0)
            return 0;
    }
    if(len > dataLeft)
        len = dataLeft;
    if(!recvRaw(fd, buf, len))
        return -1;
    for(u32 i = 0; i < len; i++)
        buf[i] ^= mask[maskPos++ & 3];
    dataLeft -= len;
    return (s32)len;
}
