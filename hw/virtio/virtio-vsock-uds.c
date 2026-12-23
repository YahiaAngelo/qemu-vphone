/*
 * virtio-vsock with a userspace datapath and a Unix-socket host side
 *
 * vhost-vsock (the kernel datapath) never sends VIRTIO_VSOCK_OP_CREDIT_REQUEST.
 * iOS's virtio-vsock driver never sends a CREDIT_UPDATE while it only receives:
 * a host-to-guest transfer longer than the guest's receive buffer (256 KiB)
 * stalls forever.  This device runs the vsock protocol in QEMU and asks the
 * guest for credit whenever the window runs low.
 *
 * Host side (Firecracker's "hybrid vsock" protocol):
 *  - host-initiated: connect to the Unix socket "uds-path", write
 *    "CONNECT <guest port>\n", read "OK <host port>\n", then the stream;
 *  - guest-initiated (to CID 2, port P): QEMU connects to "<uds-path>_P".
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or
 * (at your option) any later version.  See the COPYING file in the
 * top-level directory.
 */

#include "qemu/osdep.h"
#include <sys/socket.h>
#include <sys/un.h>
#include "standard-headers/linux/virtio_ids.h"
#include "standard-headers/linux/virtio_vsock.h"
#include "qapi/error.h"
#include "hw/virtio/virtio.h"
#include "hw/virtio/virtio-pci.h"
#include "hw/virtio/vhost-vsock-common.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/error-report.h"
#include "qemu/iov.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "system/runstate.h"
#include "system/system.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_VIRTIO_VSOCK_UDS "virtio-vsock-uds"
OBJECT_DECLARE_SIMPLE_TYPE(VirtIOVsockUds, VIRTIO_VSOCK_UDS)

#define HOST_CID 2
#define HDR_LEN ((size_t)sizeof(struct virtio_vsock_hdr))
#define BOUNCE_LEN (64 * 1024)
#define CREDIT_RETRY_MS 10

enum conn_state { CONN_HANDSHAKE, CONN_CONNECTING, CONN_CONNECTED };

typedef struct VsockConn {
    struct VirtIOVsockUds *s;
    int fd;
    enum conn_state state;
    uint32_t host_port, guest_port;
    /* host -> guest: the guest's window */
    uint32_t peer_buf_alloc, peer_fwd_cnt, tx_cnt;
    bool credit_req_out;    /* CREDIT_REQUEST sent, nothing heard since */
    uint32_t credit_req_tx; /* tx_cnt when the last one went out */
    /* guest -> host: our window */
    uint32_t fwd_cnt, fwd_cnt_reported;
    GByteArray *pending;    /* guest data the socket has not taken yet */
    bool host_eof;          /* the socket's read side ended */
    bool guest_send_done;   /* guest SHUTDOWN(SEND): shut the socket's write side */
    bool guest_rcv_done;    /* guest SHUTDOWN(RCV): stop reading */
    bool closing;           /* guest closed: drop after the pending data */
    bool fd_rd, fd_wr;
    char line[64];
    size_t line_len;
} VsockConn;

struct VirtIOVsockUds {
    VirtIODevice parent_obj;
    uint64_t guest_cid;
    char *uds_path;
    uint32_t buf_alloc;
    bool credit_request;
    VirtQueue *rx_vq, *tx_vq, *event_vq;
    int listen_fd;
    GHashTable *conns;      /* (host_port << 32 | guest_port) -> VsockConn */
    GQueue ctrl;            /* struct virtio_vsock_hdr * waiting for RX buffers */
    bool rx_starved;
    uint32_t next_port;
    QEMUTimer *credit_timer;
    uint8_t bounce[BOUNCE_LEN];
    int debug;
    VMChangeStateEntry *vmstate_entry;
    bool restored;          /* tell the guest its connections are gone once it runs */
    Notifier exit_notifier;
};

static const char *op_name(uint16_t op)
{
    static const char *n[] = { "INVALID", "REQUEST", "RESPONSE", "RST",
                               "SHUTDOWN", "RW", "CREDIT_UPDATE",
                               "CREDIT_REQUEST" };
    return op < ARRAY_SIZE(n) ? n[op] : "?";
}

static void dbg_hdr(VirtIOVsockUds *s, const char *dir,
                    const struct virtio_vsock_hdr *h)
{
    uint16_t op = le16_to_cpu(h->op);
    if (!s->debug || (op == VIRTIO_VSOCK_OP_RW && s->debug < 2)) {
        return;
    }
    fprintf(stderr, "vsock-uds %s %s %" PRIu64 ":%u->%" PRIu64 ":%u type=%u "
            "len=%u flags=%u buf_alloc=%u fwd_cnt=%u\n", dir, op_name(op),
            le64_to_cpu(h->src_cid), le32_to_cpu(h->src_port),
            le64_to_cpu(h->dst_cid), le32_to_cpu(h->dst_port),
            le16_to_cpu(h->type), le32_to_cpu(h->len),
            le32_to_cpu(h->flags), le32_to_cpu(h->buf_alloc),
            le32_to_cpu(h->fwd_cnt));
}

static void set_nonblock(int fd)
{
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
}

static uint64_t conn_key(uint32_t host_port, uint32_t guest_port)
{
    return (uint64_t)host_port << 32 | guest_port;
}

static uint32_t peer_free(VsockConn *c)
{
    uint32_t used = c->tx_cnt - c->peer_fwd_cnt;
    return used >= c->peer_buf_alloc ? 0 : c->peer_buf_alloc - used;
}

static void fill_hdr(VirtIOVsockUds *s, struct virtio_vsock_hdr *h,
                     uint32_t host_port, uint32_t guest_port, uint16_t op,
                     uint32_t flags, uint32_t len, VsockConn *c)
{
    memset(h, 0, sizeof(*h));
    h->src_cid = cpu_to_le64(HOST_CID);
    h->dst_cid = cpu_to_le64(s->guest_cid);
    h->src_port = cpu_to_le32(host_port);
    h->dst_port = cpu_to_le32(guest_port);
    h->len = cpu_to_le32(len);
    h->type = cpu_to_le16(VIRTIO_VSOCK_TYPE_STREAM);
    h->op = cpu_to_le16(op);
    h->flags = cpu_to_le32(flags);
    h->buf_alloc = cpu_to_le32(s->buf_alloc);
    if (c) {
        h->fwd_cnt = cpu_to_le32(c->fwd_cnt);
        c->fwd_cnt_reported = c->fwd_cnt;
    }
}

static void rx_flush(VirtIOVsockUds *s);
static void conn_update_handlers(VsockConn *c);

static void queue_ctrl(VirtIOVsockUds *s, uint32_t host_port,
                       uint32_t guest_port, uint16_t op, uint32_t flags,
                       VsockConn *c)
{
    struct virtio_vsock_hdr *h = g_new(struct virtio_vsock_hdr, 1);
    fill_hdr(s, h, host_port, guest_port, op, flags, 0, c);
    g_queue_push_tail(&s->ctrl, h);
}

/* Control packets go first, in order; false if the RX queue ran dry. */
static bool ctrl_flush(VirtIOVsockUds *s)
{
    VirtIODevice *vdev = VIRTIO_DEVICE(s);
    bool pushed = false, ok = true;
    struct virtio_vsock_hdr *h;

    if (!(vdev->status & VIRTIO_CONFIG_S_DRIVER_OK)) {
        return false;
    }
    while ((h = g_queue_peek_head(&s->ctrl))) {
        VirtQueueElement *elem = virtqueue_pop(s->rx_vq,
                                               sizeof(VirtQueueElement));
        if (!elem) {
            s->rx_starved = true;
            ok = false;
            break;
        }
        if (iov_size(elem->in_sg, elem->in_num) < HDR_LEN) {
            virtqueue_detach_element(s->rx_vq, elem, 0);
            g_free(elem);
            virtio_error(vdev, "vsock-uds: RX buffer smaller than a header");
            return false;
        }
        dbg_hdr(s, "->guest", h);
        iov_from_buf(elem->in_sg, elem->in_num, 0, h, HDR_LEN);
        virtqueue_push(s->rx_vq, elem, HDR_LEN);
        g_free(elem);
        g_free(g_queue_pop_head(&s->ctrl));
        pushed = true;
    }
    if (pushed) {
        virtio_notify(vdev, s->rx_vq);
    }
    return ok;
}

static void conn_free(VsockConn *c)
{
    VirtIOVsockUds *s = c->s;
    if (c->fd >= 0) {
        qemu_set_fd_handler(c->fd, NULL, NULL, NULL);
        close(c->fd);
    }
    if (s->debug) {
        fprintf(stderr, "vsock-uds conn %u<->%u closed (to guest %u, "
                "from guest %u bytes)\n", c->host_port, c->guest_port,
                c->tx_cnt, c->fwd_cnt);
    }
    g_hash_table_remove(s->conns,
                        &(uint64_t){ conn_key(c->host_port, c->guest_port) });
}

/* Abort a connection: RST to the guest (if it knows it) and close. */
static void conn_reset(VsockConn *c)
{
    VirtIOVsockUds *s = c->s;
    if (c->state != CONN_HANDSHAKE) {
        queue_ctrl(s, c->host_port, c->guest_port, VIRTIO_VSOCK_OP_RST, 0,
                   NULL);
    }
    conn_free(c);
}

static void maybe_credit_update(VsockConn *c)
{
    if (c->fwd_cnt - c->fwd_cnt_reported >= c->s->buf_alloc / 4) {
        queue_ctrl(c->s, c->host_port, c->guest_port,
                   VIRTIO_VSOCK_OP_CREDIT_UPDATE, 0, c);
    }
}

/* After the pending data drained: honour the guest's shutdowns. */
static bool conn_after_drain(VsockConn *c)
{
    if (c->pending->len) {
        return false;
    }
    if (c->closing) {
        VirtIOVsockUds *s = c->s;
        queue_ctrl(s, c->host_port, c->guest_port, VIRTIO_VSOCK_OP_RST, 0,
                   NULL);
        conn_free(c);
        return true;
    }
    if (c->guest_send_done) {
        shutdown(c->fd, SHUT_WR);
    }
    return false;
}

static void conn_write_ready(void *opaque)
{
    VsockConn *c = opaque;
    VirtIOVsockUds *s = c->s;
    while (c->pending->len) {
        ssize_t n = send(c->fd, c->pending->data, c->pending->len,
                         MSG_NOSIGNAL | MSG_DONTWAIT);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            conn_reset(c);
            ctrl_flush(s);
            return;
        }
        g_byte_array_remove_range(c->pending, 0, n);
        c->fwd_cnt += n;
    }
    maybe_credit_update(c);
    if (!conn_after_drain(c)) {
        conn_update_handlers(c);
    }
    rx_flush(s);
}

/*
 * Ask the guest for its window: once it is half used, again after every
 * further eighth of it, and (credit_timer) every CREDIT_RETRY_MS while it is
 * shut.  The guest answers at once, with what its reader has consumed.
 */
static void conn_ask_credit(VsockConn *c, uint32_t room)
{
    VirtIOVsockUds *s = c->s;
    if (!s->credit_request || room >= c->peer_buf_alloc / 2) {
        return;
    }
    if (!c->credit_req_out &&
        (!room || c->tx_cnt - c->credit_req_tx >= c->peer_buf_alloc / 8)) {
        queue_ctrl(s, c->host_port, c->guest_port,
                   VIRTIO_VSOCK_OP_CREDIT_REQUEST, 0, c);
        c->credit_req_out = true;
        c->credit_req_tx = c->tx_cnt;
    }
    if (!room && !timer_pending(s->credit_timer)) {
        timer_mod(s->credit_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + CREDIT_RETRY_MS);
    }
}

/* Move socket data into guest RX buffers while the guest has room. */
static void conn_deliver(VsockConn *c)
{
    VirtIOVsockUds *s = c->s;
    VirtIODevice *vdev = VIRTIO_DEVICE(s);
    bool pushed = false;

    while (c->state == CONN_CONNECTED && !c->host_eof && !c->guest_rcv_done
           && !c->closing && !s->rx_starved) {
        uint32_t room = peer_free(c);
        VirtQueueElement *elem;
        size_t cap;
        ssize_t n;
        struct virtio_vsock_hdr h;

        conn_ask_credit(c, room);
        if (!room) {
            break;
        }
        elem = virtqueue_pop(s->rx_vq, sizeof(VirtQueueElement));
        if (!elem) {
            s->rx_starved = true;
            break;
        }
        cap = iov_size(elem->in_sg, elem->in_num);
        if (cap <= HDR_LEN) {
            virtqueue_detach_element(s->rx_vq, elem, 0);
            g_free(elem);
            virtio_error(vdev, "vsock-uds: RX buffer smaller than a header");
            break;
        }
        cap = MIN(MIN(cap - HDR_LEN, room), BOUNCE_LEN);
        n = recv(c->fd, s->bounce, cap, MSG_DONTWAIT);
        if (n <= 0) {
            virtqueue_unpop(s->rx_vq, elem, 0);
            g_free(elem);
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK ||
                          errno == EINTR)) {
                break;
            }
            if (n < 0) {
                conn_reset(c);
                goto out;
            }
            /* EOF: we send no more */
            c->host_eof = true;
            queue_ctrl(s, c->host_port, c->guest_port,
                       VIRTIO_VSOCK_OP_SHUTDOWN, VIRTIO_VSOCK_SHUTDOWN_SEND,
                       c);
            break;
        }
        fill_hdr(s, &h, c->host_port, c->guest_port, VIRTIO_VSOCK_OP_RW, 0,
                 n, c);
        dbg_hdr(s, "->guest", &h);
        iov_from_buf(elem->in_sg, elem->in_num, 0, &h, HDR_LEN);
        iov_from_buf(elem->in_sg, elem->in_num, HDR_LEN, s->bounce, n);
        virtqueue_push(s->rx_vq, elem, HDR_LEN + n);
        g_free(elem);
        c->tx_cnt += n;
        pushed = true;
    }
    conn_update_handlers(c);
out:
    if (pushed) {
        virtio_notify(vdev, s->rx_vq);
    }
}

static void conn_read_ready(void *opaque);

static void conn_update_handlers(VsockConn *c)
{
    VirtIOVsockUds *s = c->s;
    bool rd, wr;

    if (c->state == CONN_HANDSHAKE) {
        rd = true;
    } else {
        rd = c->state == CONN_CONNECTED && !c->host_eof && !c->guest_rcv_done
             && !c->closing && !s->rx_starved && peer_free(c) > 0;
    }
    wr = c->pending->len > 0;
    if (rd != c->fd_rd || wr != c->fd_wr) {
        c->fd_rd = rd;
        c->fd_wr = wr;
        qemu_set_fd_handler(c->fd, rd ? conn_read_ready : NULL,
                            wr ? conn_write_ready : NULL, c);
    }
}

static VsockConn *conn_new(VirtIOVsockUds *s, int fd, enum conn_state st,
                           uint32_t host_port, uint32_t guest_port)
{
    VsockConn *c = g_new0(VsockConn, 1);
    uint64_t *key = g_new(uint64_t, 1);

    c->s = s;
    c->fd = fd;
    c->state = st;
    c->host_port = host_port;
    c->guest_port = guest_port;
    c->pending = g_byte_array_new();
    *key = conn_key(host_port, guest_port);
    g_hash_table_insert(s->conns, key, c);
    return c;
}

static void conn_destroy(gpointer p)
{
    VsockConn *c = p;
    g_byte_array_unref(c->pending);
    g_free(c);
}

static bool port_in_use(VirtIOVsockUds *s, uint32_t port)
{
    GHashTableIter it;
    VsockConn *c;
    g_hash_table_iter_init(&it, s->conns);
    while (g_hash_table_iter_next(&it, NULL, (gpointer *)&c)) {
        if (c->host_port == port) {
            return true;
        }
    }
    return false;
}

/* "CONNECT <port>\n" from a host client. */
static void conn_handshake(VsockConn *c)
{
    VirtIOVsockUds *s = c->s;
    char buf[64];
    ssize_t n = recv(c->fd, buf, sizeof(c->line) - 1 - c->line_len,
                     MSG_PEEK | MSG_DONTWAIT);
    char *nl;
    unsigned long port;
    uint32_t host_port;
    uint64_t *key;

    if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
        return;
    }
    if (n <= 0) {
        conn_free(c);
        return;
    }
    nl = memchr(buf, '\n', n);
    if (nl) {
        n = nl - buf + 1;
    }
    n = recv(c->fd, c->line + c->line_len, n, MSG_DONTWAIT);
    if (n <= 0) {
        conn_free(c);
        return;
    }
    c->line_len += n;
    c->line[c->line_len] = 0;
    if (!nl) {
        if (c->line_len >= sizeof(c->line) - 1) {
            conn_free(c);
        }
        return;
    }
    if (sscanf(c->line, "CONNECT %lu", &port) != 1 || port > UINT32_MAX) {
        const char err[] = "ERR bad CONNECT line\n";
        (void)!write(c->fd, err, sizeof(err) - 1);
        conn_free(c);
        return;
    }
    do {
        host_port = s->next_port++;
        if (s->next_port < 49152) {
            s->next_port = 49152;
        }
    } while (port_in_use(s, host_port));
    /* re-key the connection under its ports */
    if (g_hash_table_steal_extended(s->conns,
                                    &(uint64_t){ conn_key(c->host_port,
                                                          c->guest_port) },
                                    (gpointer *)&key, NULL)) {
        g_free(key);
    }
    c->host_port = host_port;
    c->guest_port = port;
    key = g_new(uint64_t, 1);
    *key = conn_key(host_port, port);
    g_hash_table_insert(s->conns, key, c);
    c->state = CONN_CONNECTING;
    queue_ctrl(s, host_port, port, VIRTIO_VSOCK_OP_REQUEST, 0, c);
    conn_update_handlers(c);
    rx_flush(s);
}

static void conn_read_ready(void *opaque)
{
    VsockConn *c = opaque;
    VirtIOVsockUds *s = c->s;
    if (c->state == CONN_HANDSHAKE) {
        conn_handshake(c);
    } else {
        conn_deliver(c);
    }
    ctrl_flush(s);
}

static void listen_accept(void *opaque)
{
    VirtIOVsockUds *s = opaque;
    VsockConn *c;
    int fd = qemu_accept(s->listen_fd, NULL, NULL);
    if (fd < 0) {
        return;
    }
    set_nonblock(fd);
    /* parked under a key no packet uses until its CONNECT line arrives */
    c = conn_new(s, fd, CONN_HANDSHAKE, 0, (uint32_t)fd | 0x80000000u);
    conn_update_handlers(c);
}

static void rx_flush(VirtIOVsockUds *s)
{
    GHashTableIter it;
    uint64_t *key;
    GArray *keys;
    guint i;

    if (!ctrl_flush(s)) {
        return;
    }
    /* conn_deliver() may drop its connection: walk a copy of the keys */
    keys = g_array_new(false, false, sizeof(uint64_t));
    g_hash_table_iter_init(&it, s->conns);
    while (g_hash_table_iter_next(&it, (gpointer *)&key, NULL)) {
        g_array_append_val(keys, *key);
    }
    for (i = 0; i < keys->len && !s->rx_starved; i++) {
        VsockConn *c = g_hash_table_lookup(s->conns,
                                           &g_array_index(keys, uint64_t, i));
        if (c) {
            conn_deliver(c);
        }
        if (!ctrl_flush(s)) {
            break;
        }
    }
    g_array_free(keys, true);
}

static void credit_timer_cb(void *opaque)
{
    VirtIOVsockUds *s = opaque;
    GHashTableIter it;
    VsockConn *c;
    bool starved = false;

    g_hash_table_iter_init(&it, s->conns);
    while (g_hash_table_iter_next(&it, NULL, (gpointer *)&c)) {
        if (c->state == CONN_CONNECTED && !c->host_eof && !c->closing &&
            !c->guest_rcv_done && !peer_free(c)) {
            /* still shut: re-ask (the last answer may predate the read) */
            c->credit_req_out = false;
            starved = true;
            conn_ask_credit(c, 0);
        }
    }
    ctrl_flush(s);
    if (starved) {
        timer_mod(s->credit_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + CREDIT_RETRY_MS);
    }
}

/* Guest connects to a host port: QEMU connects to "<uds-path>_<port>". */
static void guest_connect(VirtIOVsockUds *s, const struct virtio_vsock_hdr *h)
{
    uint32_t host_port = le32_to_cpu(h->dst_port);
    uint32_t guest_port = le32_to_cpu(h->src_port);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    VsockConn *c;
    int fd;

    snprintf(sa.sun_path, sizeof(sa.sun_path), "%s_%u", s->uds_path,
             host_port);
    fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0 || connect(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        if (fd >= 0) {
            close(fd);
        }
        queue_ctrl(s, host_port, guest_port, VIRTIO_VSOCK_OP_RST, 0, NULL);
        return;
    }
    set_nonblock(fd);
    c = conn_new(s, fd, CONN_CONNECTED, host_port, guest_port);
    c->peer_buf_alloc = le32_to_cpu(h->buf_alloc);
    c->peer_fwd_cnt = le32_to_cpu(h->fwd_cnt);
    queue_ctrl(s, host_port, guest_port, VIRTIO_VSOCK_OP_RESPONSE, 0, c);
    conn_update_handlers(c);
}

static void conn_guest_data(VsockConn *c, const uint8_t *data, size_t len)
{
    size_t off = 0;
    if (c->guest_send_done || c->closing) {
        return;
    }
    while (!c->pending->len && off < len) {
        ssize_t n = send(c->fd, data + off, len - off,
                         MSG_NOSIGNAL | MSG_DONTWAIT);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            conn_reset(c);
            return;
        }
        off += n;
        c->fwd_cnt += n;
    }
    if (off < len) {
        g_byte_array_append(c->pending, data + off, len - off);
    }
    maybe_credit_update(c);
    conn_update_handlers(c);
}

static void handle_pkt(VirtIOVsockUds *s, const struct virtio_vsock_hdr *h,
                       const uint8_t *payload)
{
    uint16_t op = le16_to_cpu(h->op);
    uint32_t host_port = le32_to_cpu(h->dst_port);
    uint32_t guest_port = le32_to_cpu(h->src_port);
    uint32_t len = le32_to_cpu(h->len);
    VsockConn *c;

    dbg_hdr(s, "<-guest", h);
    if (le64_to_cpu(h->dst_cid) != HOST_CID) {
        return;
    }
    if (le16_to_cpu(h->type) != VIRTIO_VSOCK_TYPE_STREAM) {
        if (op != VIRTIO_VSOCK_OP_RST) {
            queue_ctrl(s, host_port, guest_port, VIRTIO_VSOCK_OP_RST, 0, NULL);
        }
        return;
    }
    c = g_hash_table_lookup(s->conns,
                            &(uint64_t){ conn_key(host_port, guest_port) });
    if (!c) {
        if (op == VIRTIO_VSOCK_OP_REQUEST) {
            guest_connect(s, h);
        } else if (op != VIRTIO_VSOCK_OP_RST) {
            queue_ctrl(s, host_port, guest_port, VIRTIO_VSOCK_OP_RST, 0, NULL);
        }
        return;
    }
    /* every packet carries the guest's window */
    c->peer_buf_alloc = le32_to_cpu(h->buf_alloc);
    c->peer_fwd_cnt = le32_to_cpu(h->fwd_cnt);
    c->credit_req_out = false;

    switch (op) {
    case VIRTIO_VSOCK_OP_RESPONSE:
        if (c->state == CONN_CONNECTING) {
            char ok[32];
            int n = snprintf(ok, sizeof(ok), "OK %u\n", c->host_port);
            c->state = CONN_CONNECTED;
            if (send(c->fd, ok, n, MSG_NOSIGNAL | MSG_DONTWAIT) != n) {
                conn_reset(c);
                return;
            }
        }
        break;
    case VIRTIO_VSOCK_OP_RST:
        conn_free(c);
        return;
    case VIRTIO_VSOCK_OP_SHUTDOWN: {
        uint32_t f = le32_to_cpu(h->flags);
        if (f & VIRTIO_VSOCK_SHUTDOWN_SEND) {
            c->guest_send_done = true;
        }
        if (f & VIRTIO_VSOCK_SHUTDOWN_RCV) {
            c->guest_rcv_done = true;
        }
        if (c->guest_send_done && c->guest_rcv_done) {
            c->closing = true;
        }
        if (conn_after_drain(c)) {
            return;
        }
        break;
    }
    case VIRTIO_VSOCK_OP_RW:
        if (c->state == CONN_CONNECTED) {
            conn_guest_data(c, payload, len);
            /* conn_guest_data may have reset it */
            if (!g_hash_table_lookup(s->conns, &(uint64_t){
                                     conn_key(host_port, guest_port) })) {
                return;
            }
        }
        break;
    case VIRTIO_VSOCK_OP_CREDIT_REQUEST:
        queue_ctrl(s, host_port, guest_port, VIRTIO_VSOCK_OP_CREDIT_UPDATE, 0,
                   c);
        break;
    case VIRTIO_VSOCK_OP_REQUEST:
        conn_reset(c);
        return;
    default:
        break;
    }
    conn_update_handlers(c);
}

static void handle_tx(VirtIODevice *vdev, VirtQueue *vq)
{
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(vdev);
    VirtQueueElement *elem;
    bool pushed = false;

    while ((elem = virtqueue_pop(vq, sizeof(VirtQueueElement)))) {
        struct virtio_vsock_hdr h;
        size_t size = iov_size(elem->out_sg, elem->out_num);
        uint8_t *payload = NULL;
        uint32_t len;

        if (iov_to_buf(elem->out_sg, elem->out_num, 0, &h, HDR_LEN) ==
            HDR_LEN) {
            len = le32_to_cpu(h.len);
            if (le16_to_cpu(h.op) != VIRTIO_VSOCK_OP_RW) {
                len = 0;
            }
            if (HDR_LEN + len <= size) {
                h.len = cpu_to_le32(len);
                if (len) {
                    payload = g_malloc(len);
                    iov_to_buf(elem->out_sg, elem->out_num, HDR_LEN, payload,
                               len);
                }
                handle_pkt(s, &h, payload);
                g_free(payload);
            }
        }
        virtqueue_push(vq, elem, 0);
        g_free(elem);
        pushed = true;
    }
    if (pushed) {
        virtio_notify(vdev, vq);
    }
    rx_flush(s);
}

static void handle_rx(VirtIODevice *vdev, VirtQueue *vq)
{
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(vdev);
    GHashTableIter it;
    VsockConn *c;

    s->rx_starved = false;
    rx_flush(s);
    g_hash_table_iter_init(&it, s->conns);
    while (g_hash_table_iter_next(&it, NULL, (gpointer *)&c)) {
        conn_update_handlers(c);
    }
}

static void handle_event(VirtIODevice *vdev, VirtQueue *vq)
{
}

static void close_all(VirtIOVsockUds *s)
{
    GHashTableIter it;
    VsockConn *c;
    g_hash_table_iter_init(&it, s->conns);
    while (g_hash_table_iter_next(&it, NULL, (gpointer *)&c)) {
        if (c->fd >= 0) {
            qemu_set_fd_handler(c->fd, NULL, NULL, NULL);
            close(c->fd);
            c->fd = -1;
        }
    }
    g_hash_table_remove_all(s->conns);
    while (!g_queue_is_empty(&s->ctrl)) {
        g_free(g_queue_pop_head(&s->ctrl));
    }
}

/*
 * The host's ends of the connections do not survive a restore. The guest
 * learns that from the event the specification has for it, resets its
 * sockets and goes on listening.
 */
static void send_transport_reset(VirtIOVsockUds *s)
{
    struct virtio_vsock_event event = {
        .id = cpu_to_le32(VIRTIO_VSOCK_EVENT_TRANSPORT_RESET),
    };
    VirtQueueElement *elem = virtqueue_pop(s->event_vq, sizeof(*elem));

    if (!elem) {
        warn_report("virtio-vsock-uds: no buffer to tell the guest of the restore");
        return;
    }
    if (iov_from_buf(elem->in_sg, elem->in_num, 0, &event,
                     sizeof(event)) != sizeof(event)) {
        virtqueue_detach_element(s->event_vq, elem, 0);
    } else {
        virtqueue_push(s->event_vq, elem, sizeof(event));
        virtio_notify(VIRTIO_DEVICE(s), s->event_vq);
    }
    g_free(elem);
}

static void vsock_uds_run_state(void *opaque, bool running, RunState state)
{
    VirtIOVsockUds *s = opaque;

    if (running && s->restored) {
        s->restored = false;
        send_transport_reset(s);
    }
}

static int vsock_uds_post_load(void *opaque, int version_id)
{
    VirtIOVsockUds *s = opaque;

    s->restored = virtio_queue_get_addr(VIRTIO_DEVICE(s), 2) != 0;
    return 0;
}

static void vsock_uds_reset(VirtIODevice *vdev)
{
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(vdev);
    close_all(s);
    s->rx_starved = false;
    if (s->credit_timer) {
        timer_del(s->credit_timer);
    }
}

static int vsock_uds_set_status(VirtIODevice *vdev, uint8_t status)
{
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(vdev);
    if (status & VIRTIO_CONFIG_S_DRIVER_OK) {
        rx_flush(s);
    }
    return 0;
}

static void vsock_uds_get_config(VirtIODevice *vdev, uint8_t *config)
{
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(vdev);
    struct virtio_vsock_config cfg = {};
    stq_le_p(&cfg.guest_cid, s->guest_cid);
    memcpy(config, &cfg, sizeof(cfg));
}

static uint64_t vsock_uds_get_features(VirtIODevice *vdev, uint64_t f,
                                       Error **errp)
{
    return f;
}

/* QEMU exits without unrealizing: drop the socket, or tools would still pick it */
static void vsock_uds_exit(Notifier *n, void *data)
{
    VirtIOVsockUds *s = container_of(n, VirtIOVsockUds, exit_notifier);
    if (s->listen_fd >= 0) {
        unlink(s->uds_path);
    }
}

static void vsock_uds_realize(DeviceState *dev, Error **errp)
{
    VirtIODevice *vdev = VIRTIO_DEVICE(dev);
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(dev);
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    const char *dbg = getenv("VPHONE_VSOCK_DEBUG");

    if (s->guest_cid <= 2 || s->guest_cid >= UINT32_MAX) {
        error_setg(errp, "guest-cid property is missing or invalid");
        return;
    }
    if (!s->uds_path || strlen(s->uds_path) + 12 >= sizeof(sa.sun_path)) {
        error_setg(errp, "uds-path property is missing or too long");
        return;
    }
    s->debug = dbg ? atoi(dbg) : 0;
    unlink(s->uds_path);
    s->listen_fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    pstrcpy(sa.sun_path, sizeof(sa.sun_path), s->uds_path);
    if (s->listen_fd < 0 ||
        bind(s->listen_fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 ||
        listen(s->listen_fd, 16) < 0) {
        error_setg_errno(errp, errno, "vsock-uds: cannot listen on %s",
                         s->uds_path);
        if (s->listen_fd >= 0) {
            close(s->listen_fd);
        }
        s->listen_fd = -1;
        return;
    }
    set_nonblock(s->listen_fd);

    virtio_init(vdev, VIRTIO_ID_VSOCK, sizeof(struct virtio_vsock_config));
    /* 256 entries: a 4 KiB, page-aligned descriptor table (see vhost-vsock) */
    s->rx_vq = virtio_add_queue(vdev, VHOST_VSOCK_QUEUE_SIZE, handle_rx);
    s->tx_vq = virtio_add_queue(vdev, VHOST_VSOCK_QUEUE_SIZE, handle_tx);
    s->event_vq = virtio_add_queue(vdev, VHOST_VSOCK_QUEUE_SIZE, handle_event);
    s->conns = g_hash_table_new_full(g_int64_hash, g_int64_equal, g_free,
                                     conn_destroy);
    g_queue_init(&s->ctrl);
    s->next_port = 49152;
    s->credit_timer = timer_new_ms(QEMU_CLOCK_REALTIME, credit_timer_cb, s);
    qemu_set_fd_handler(s->listen_fd, listen_accept, NULL, s);
    s->exit_notifier.notify = vsock_uds_exit;
    qemu_add_exit_notifier(&s->exit_notifier);

    s->vmstate_entry = qemu_add_vm_change_state_handler(vsock_uds_run_state, s);
}

static void vsock_uds_unrealize(DeviceState *dev)
{
    VirtIODevice *vdev = VIRTIO_DEVICE(dev);
    VirtIOVsockUds *s = VIRTIO_VSOCK_UDS(dev);

    qemu_del_vm_change_state_handler(s->vmstate_entry);
    qemu_remove_exit_notifier(&s->exit_notifier);
    close_all(s);
    g_hash_table_destroy(s->conns);
    timer_free(s->credit_timer);
    if (s->listen_fd >= 0) {
        qemu_set_fd_handler(s->listen_fd, NULL, NULL, NULL);
        close(s->listen_fd);
        unlink(s->uds_path);
    }
    virtio_delete_queue(s->rx_vq);
    virtio_delete_queue(s->tx_vq);
    virtio_delete_queue(s->event_vq);
    virtio_cleanup(vdev);
}

static const VMStateDescription vmstate_vsock_uds = {
    .name = "virtio-vsock-uds",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = vsock_uds_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_VIRTIO_DEVICE,
        VMSTATE_END_OF_LIST()
    },
};

static const Property vsock_uds_properties[] = {
    DEFINE_PROP_UINT64("guest-cid", VirtIOVsockUds, guest_cid, 0),
    DEFINE_PROP_STRING("uds-path", VirtIOVsockUds, uds_path),
    DEFINE_PROP_UINT32("buf-alloc", VirtIOVsockUds, buf_alloc, 1024 * 1024),
    DEFINE_PROP_BOOL("credit-request", VirtIOVsockUds, credit_request, true),
};

static void vsock_uds_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    VirtioDeviceClass *vdc = VIRTIO_DEVICE_CLASS(klass);

    device_class_set_props(dc, vsock_uds_properties);
    dc->vmsd = &vmstate_vsock_uds;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    vdc->realize = vsock_uds_realize;
    vdc->unrealize = vsock_uds_unrealize;
    vdc->get_features = vsock_uds_get_features;
    vdc->get_config = vsock_uds_get_config;
    vdc->set_status = vsock_uds_set_status;
    vdc->reset = vsock_uds_reset;
}

static const TypeInfo vsock_uds_info = {
    .name = TYPE_VIRTIO_VSOCK_UDS,
    .parent = TYPE_VIRTIO_DEVICE,
    .instance_size = sizeof(VirtIOVsockUds),
    .class_init = vsock_uds_class_init,
};

/* virtio-vsock-uds-pci */

#define TYPE_VIRTIO_VSOCK_UDS_PCI "virtio-vsock-uds-pci-base"
OBJECT_DECLARE_SIMPLE_TYPE(VirtIOVsockUdsPCI, VIRTIO_VSOCK_UDS_PCI)

struct VirtIOVsockUdsPCI {
    VirtIOPCIProxy parent_obj;
    VirtIOVsockUds vdev;
};

static const Property vsock_uds_pci_properties[] = {
    DEFINE_PROP_UINT32("vectors", VirtIOPCIProxy, nvectors, 3),
};

static void vsock_uds_pci_realize(VirtIOPCIProxy *vpci_dev, Error **errp)
{
    VirtIOVsockUdsPCI *dev = VIRTIO_VSOCK_UDS_PCI(vpci_dev);
    DeviceState *vdev = DEVICE(&dev->vdev);

    virtio_pci_force_virtio_1(vpci_dev);
    qdev_realize(vdev, BUS(&vpci_dev->bus), errp);
}

static void vsock_uds_pci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    VirtioPCIClass *k = VIRTIO_PCI_CLASS(klass);
    PCIDeviceClass *pcidev_k = PCI_DEVICE_CLASS(klass);

    k->realize = vsock_uds_pci_realize;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    device_class_set_props(dc, vsock_uds_pci_properties);
    pcidev_k->vendor_id = PCI_VENDOR_ID_REDHAT_QUMRANET;
    pcidev_k->device_id = PCI_DEVICE_ID_VIRTIO_VSOCK;
    pcidev_k->revision = 0x00;
    pcidev_k->class_id = PCI_CLASS_COMMUNICATION_OTHER;
}

static void vsock_uds_pci_instance_init(Object *obj)
{
    VirtIOVsockUdsPCI *dev = VIRTIO_VSOCK_UDS_PCI(obj);
    virtio_instance_init_common(obj, &dev->vdev, sizeof(dev->vdev),
                                TYPE_VIRTIO_VSOCK_UDS);
}

static const VirtioPCIDeviceTypeInfo vsock_uds_pci_info = {
    .base_name             = TYPE_VIRTIO_VSOCK_UDS_PCI,
    .generic_name          = "virtio-vsock-uds-pci",
    .instance_size = sizeof(VirtIOVsockUdsPCI),
    .instance_init = vsock_uds_pci_instance_init,
    .class_init    = vsock_uds_pci_class_init,
};

static void vsock_uds_register(void)
{
    type_register_static(&vsock_uds_info);
    virtio_pci_types_register(&vsock_uds_pci_info);
}

type_init(vsock_uds_register)
