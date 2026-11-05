/*
 * SDV ECU data bus - UDP loopback implementation.
 */

#include "ecu_bus.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include <poll.h>

#include <jpeglib.h>

#define SDV_BASE_PORT 6001
/* Maximum IPv4 UDP payload. */
#define SDV_MAX_DATAGRAM 65507

static int g_socket = -1;
static int g_rx_socket = -1;
static struct sockaddr_in g_addr[SDV_DOMAIN_COUNT];

void ecu_bus_init(void) {
  g_socket = socket(AF_INET, SOCK_DGRAM, 0);
  if (g_socket < 0)
    return;

  int flags = fcntl(g_socket, F_GETFL, 0);
  fcntl(g_socket, F_SETFL, flags | O_NONBLOCK);

  // Large send buffer: sensor frames are fragmented into ~64 KB datagrams.
  int sndbuf = 2 * 1024 * 1024;
  setsockopt(g_socket, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

  for (int i = 0; i < SDV_DOMAIN_COUNT; ++i) {
    memset(&g_addr[i], 0, sizeof(g_addr[i]));
    g_addr[i].sin_family = AF_INET;
    g_addr[i].sin_port = htons(SDV_BASE_PORT + i);
    inet_pton(AF_INET, "127.0.0.1", &g_addr[i].sin_addr);
  }
}

void ecu_bus_send(int domain, const void *buffer, size_t length) {
  if (g_socket < 0 || domain < 0 || domain >= SDV_DOMAIN_COUNT || !buffer || length == 0)
    return;

  sendto(g_socket, buffer, length, 0, (struct sockaddr *)&g_addr[domain],
         sizeof(g_addr[domain]));
}

void ecu_bus_send_port(int port, const void *buffer, size_t length) {
  if (g_socket < 0 || !buffer || length == 0)
    return;

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons((uint16_t)port);
  inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  sendto(g_socket, buffer, length, 0, (struct sockaddr *)&addr, sizeof(addr));
}

void ecu_bus_init_rx(int port) {
  if (g_rx_socket >= 0)
    close(g_rx_socket);

  g_rx_socket = socket(AF_INET, SOCK_DGRAM, 0);
  if (g_rx_socket < 0)
    return;

  int flags = fcntl(g_rx_socket, F_GETFL, 0);
  fcntl(g_rx_socket, F_SETFL, flags | O_NONBLOCK);

  int rcvbuf = 1024 * 1024;
  setsockopt(g_rx_socket, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons((uint16_t)port);
  inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  bind(g_rx_socket, (struct sockaddr *)&addr, sizeof(addr));
}

int ecu_bus_recv(void *buffer, size_t length) {
  if (g_rx_socket < 0 || !buffer)
    return 0;
  ssize_t n = recvfrom(g_rx_socket, buffer, length, 0, NULL, NULL);
  return n > 0 ? (int)n : 0;
}

void ecu_bus_send_segments(int domain, uint16_t kind, uint32_t seq, double sim_time,
                           const void *seg0, size_t len0, const void *seg1, size_t len1) {
  static unsigned char buffer[SDV_MAX_DATAGRAM];
  const size_t max_chunk = sizeof(buffer) - sizeof(SdvHeader);
  const size_t total = len0 + len1;
  const size_t count = total == 0 ? 1 : (total + max_chunk - 1) / max_chunk;

  if (total == 0)
    return;
  if (count > 65535) {
    printf("[SDV] message too large to fragment (%zu fragments), dropped\n", count);
    return;
  }

  for (size_t i = 0; i < count; ++i) {
    const size_t offset = i * max_chunk;
    size_t chunk = total - offset;
    if (chunk > max_chunk)
      chunk = max_chunk;

    SdvHeader header;
    header.magic = SDV_MAGIC;
    header.domain = (uint16_t)domain;
    header.kind = kind;
    header.seq = seq;
    header.sim_time = sim_time;
    header.payload_len = (uint32_t)total;
    header.frag_index = (uint16_t)i;
    header.frag_count = (uint16_t)count;
    header.frag_offset = (uint32_t)offset;

    memcpy(buffer, &header, sizeof(header));

    size_t copied = 0;
    if (offset < len0) {
      size_t n = len0 - offset;
      if (n > chunk)
        n = chunk;
      if (n > 0)
        memcpy(buffer + sizeof(header), (const unsigned char *)seg0 + offset, n);
      copied = n;
    }
    if (copied < chunk) {
      const size_t src_offset = offset + copied - len0;
      memcpy(buffer + sizeof(header) + copied, (const unsigned char *)seg1 + src_offset,
             chunk - copied);
    }

    ecu_bus_send(domain, buffer, sizeof(header) + chunk);
  }
}


int ecu_bus_wait(int timeout_ms) {
  if (g_rx_socket < 0)
    return -1;
  struct pollfd pfd;
  pfd.fd = g_rx_socket;
  pfd.events = POLLIN;
  pfd.revents = 0;
  int r = poll(&pfd, 1, timeout_ms);
  return r;  /* >0 ready, 0 timeout, <0 error */
}

int ecu_bus_encode_jpeg(const unsigned char *bgra, int width, int height, int quality,
                        unsigned char **out, unsigned long *out_size) {
  if (!bgra || width <= 0 || height <= 0 || !out || !out_size)
    return 0;

  *out = NULL;
  *out_size = 0;
  if (quality < 1)
    quality = 1;
  if (quality > 100)
    quality = 100;

  unsigned char *row = malloc((size_t)width * 3);
  if (!row)
    return 0;

  struct jpeg_compress_struct cinfo;
  struct jpeg_error_mgr jerr;
  cinfo.err = jpeg_std_error(&jerr);
  jpeg_create_compress(&cinfo);

  unsigned char *buffer = NULL;
  unsigned long size = 0;
  jpeg_mem_dest(&cinfo, &buffer, &size);

  cinfo.image_width = (JDIMENSION)width;
  cinfo.image_height = (JDIMENSION)height;
  cinfo.input_components = 3;
  cinfo.in_color_space = JCS_RGB;

  jpeg_set_defaults(&cinfo);
  jpeg_set_quality(&cinfo, quality, TRUE);
  /* 4:4:4 chroma: avoid the color blur of the default 4:2:0 subsampling. */
  cinfo.comp_info[0].h_samp_factor = 1;
  cinfo.comp_info[0].v_samp_factor = 1;
  jpeg_start_compress(&cinfo, TRUE);

  while (cinfo.next_scanline < cinfo.image_height) {
    const unsigned char *src =
        bgra + (size_t)cinfo.next_scanline * (size_t)width * 4;
    for (int x = 0; x < width; ++x) {
      row[x * 3 + 0] = src[x * 4 + 2];
      row[x * 3 + 1] = src[x * 4 + 1];
      row[x * 3 + 2] = src[x * 4 + 0];
    }
    JSAMPROW scanline = row;
    jpeg_write_scanlines(&cinfo, &scanline, 1);
  }

  jpeg_finish_compress(&cinfo);
  jpeg_destroy_compress(&cinfo);
  free(row);

  *out = buffer;
  *out_size = size;
  return 1;
}
