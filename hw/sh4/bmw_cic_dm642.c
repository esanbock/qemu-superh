/*
 * BMW CIC video DSP: a TI TMS320DM642 on the PCI bus (104C:9065), as the
 * unit's dev-dspipc (dspipc-dm642.so) uses it.
 *
 * The DSP itself is not emulated.  This is the PCI side of the chip (the
 * three BARs of its PCI port and the host registers) with memory behind
 * it, so that the driver finds its device, loads the boot loader and the
 * application image, and so that what it does next can be seen.
 *
 *   BAR0  4 MiB, prefetchable: a window on the DSP's address space; the
 *         page (address bits 31..22) is in DSPP
 *   BAR1  8 MiB: DSP addresses 0x01800000..0x01ffffff (the memory-mapped
 *         peripherals), with the PCI port's own registers at 0x01c00000
 *         and the host registers HSR/HDCR/DSPP at 0x01c1fff0
 *   BAR2  16 bytes of I/O: HSR, HDCR, DSPP
 *
 * The firmware side, as far as the driver needs it (from dspipc-dm642.so):
 *
 *   - Boot loader: written to address 0 and started with HDCR.DSPINT; it
 *     interrupts the host, which checks the loader's status block at
 *     address 8 (in the loaded image: 0, 0x8a6e4f19, the memory ranges).
 *   - Application: the host writes the image's sections, then the entry
 *     point to address 8, and polls 0x80000004 for 0xdeadbeef.  The word
 *     at 0x80000000 then points to the link's shared area S:
 *       S+0   address of the queue DSP -> host
 *       S+4   address of the queue host -> DSP
 *       S+8   error flag, S+0xc error code (an exception in the DSP)
 *     A queue is {write index, ..., read index at +0x80, ..., 32 slots of
 *     0x110 bytes at +0x100}; the indices count up, the slot is index & 31.
 *     The host interrupts with HDCR.DSPINT after writing, the DSP with
 *     INTA.
 *   - A slot holds one message: {class << 30 | channel, id, length, 0,
 *     data...}.  Class 1 channel 1 is the link's administration: command 2
 *     exchanges the protocol version (3.0), command 3 announces up to four
 *     channels {number, type, priority}; type 0x80000000 is a command
 *     channel, 0xc0000000 a stream channel.  Command 6 asks to drain a
 *     channel and is answered with command 7.
 *   - A stream message has flag bit 0 set in the fourth header word and
 *     describes buffers in the host's memory rather than carrying data:
 *     {2 (data) or 1 (empty buffers), n, ranges, last, then per range
 *     address, size, used}.  The DSP reads them as PCI master and hands
 *     them back with the same message, the first word 3.
 *
 * The video software on top (BMW's writer_dm642.so; channel 0x14 commands,
 * 0x15 debug text, 0x20 stream):
 *
 *   - A command is a block {0xffff0000, 0x00ad | id << 16, 2 | length <<
 *     16, payload, sum of all words before}.  0xe1 starts and 0xe2 stops
 *     the player; the DSP reports with blocks of id 0xe7 whose payload
 *     begins with the event (1 progress, 3 error, 4 started, 5 stopped).
 *   - The stream comes in buffers of 0x8400 bytes: "MPEG", the number of
 *     data bytes, the data from offset 8, and at 0x8000 a table: capacity
 *     at +0xc, entries used at +0x10, a serial number at +0x14, the
 *     entries {value, tag} from +0x24.  A tag with bit 31 is a property
 *     (type in bits 30..24, subtype below); else the entry is a piece of
 *     data {offset, length} of the stream selected last (property 0x79
 *     subtype 3 video, 4 audio).
 *   - H.264 arrives as the "AVC1" format: a 92-byte description (width
 *     and height at 0x1c, length of the avcC at 0x54), the avcC, then NAL
 *     units with a four-byte length each.
 *
 * What this model does with it: the video is turned into an H.264 byte
 * stream (start codes) and decoded by an ffmpeg child process into the
 * picture the DSP would put on its video port (720x480, YCbCr 4:2:2), for
 * the graphics chip's capture input (cic_dm642_video_frame()).  Audio is
 * counted and dropped.  CIC_DM642_VIDEO=<file> also keeps the byte stream,
 * CIC_DM642_DECODER=<command> replaces the decoder (H.264 on its standard
 * input, raw uyvy422 pictures of 720x480 on its output; empty: none).
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/thread.h"
#include "hw/pci/pci_device.h"
#include "hw/core/irq.h"
#include "system/address-spaces.h"
#include "hw/sh4/bmw_cic_dm642.h"

#define DM642_PAGE_BITS     22
#define DM642_PAGE_SIZE     (1u << DM642_PAGE_BITS)
#define DM642_BAR1_SIZE     (8u << 20)
#define DM642_BAR1_BASE     0x01800000u     /* DSP address of BAR1 */

/* host registers, as offsets in BAR2 and from 0x01c1fff0 in BAR1 */
#define DM642_HOSTREGS      0x0041fff0u
#define HSR                 0x0
#define HDCR                0x4
#define DSPP                0x8

#define HSR_INTSRC          0x01    /* the DSP asked for an interrupt */
#define HSR_INTAVAL         0x02    /* the interrupt pin is driven */
#define HSR_INTAM           0x04    /* interrupt masked */
#define HDCR_WARMRESET      0x01
#define HDCR_DSPINT         0x02
#define HDCR_PCIBOOT        0x04

/* the link (see the top of the file); the addresses are this model's own */
#define LDR_COMMAND         0x00000008u     /* the loader's command word */
#define APP_LINK_PTR        0x80000000u
#define APP_ALIVE           0x80000004u
#define APP_ALIVE_MAGIC     0xdeadbeefu
#define LINK_AREA           0x80000100u
#define LINK_Q_TO_HOST      0x80010000u
#define LINK_Q_TO_DSP       0x80020000u
#define Q_WRITE             0x00
#define Q_READ              0x80
#define Q_SLOTS             0x100
#define Q_NSLOTS            32
#define Q_SLOT_SIZE         0x110
#define MSG_CLASS_INTERNAL  0x40000000u
#define MSG_CLASS_COMMAND   0x80000000u
#define MSG_CLASS_STREAM    0xc0000000u
#define MSG_CLASS_MASK      0xc0000000u
#define MSG_HDR_WORDS       4
#define LINK_CH_ADMIN       1
#define ADMIN_VERSION       2
#define ADMIN_ADDCHANNEL    3
#define ADMIN_DRAIN         6
#define ADMIN_DRAIN_DONE    7
#define ADMIN_DRAIN_END     8
#define MSG_FLAG_BUFFERS    1       /* fourth header word */
#define STREAM_PROVIDE      1
#define STREAM_DATA         2
#define STREAM_RETURN       3
#define STREAM_MAX_RANGES   8
#define LINK_VERSION_MAJOR  3
#define LINK_CH_PRIORITY    2
/* what the video software opens: command 0x14 and 0x15, stream 0x20 */
#define VID_CH_COMMAND      0x14
#define VID_CH_DEBUG        0x15
#define VID_CH_STREAM       0x20

/* the player's command blocks */
#define AVP_BLOCK_MAGIC     0xad
#define AVP_GET_BIN_INFO    0x80
#define AVP_SET_DEBUG_LEVEL 0x82
#define AVP_START           0xe1
#define AVP_STOP            0xe2
#define AVP_EVENT           0xe7
#define AVP_RESUME          0xe8
#define AVP_EVENT_PROGRESS  1
#define AVP_EVENT_STARTED   4
#define AVP_EVENT_STOPPED   5

/* the stream buffers */
#define PKT_SIZE            0x8400
#define PKT_DATA            8
#define PKT_DATA_MAX        0x7ff8
#define PKT_TABLE           0x8000
#define PKT_T_USED          0x10
#define PKT_T_SERIAL        0x14
#define PKT_T_ENTRIES       0x24
#define PKT_MAX_ENTRIES     123
#define MRAE_PROPERTY       0x80000000u
#define MRAE_CONFIG         0x1e    /* codec configuration follows */
#define MRAE_STREAM         0x79
#define MRAE_SUB_VIDEO      3
#define MRAE_SUB_AUDIO      4
#define MRAE_SUB_FOURCC     0x21
#define FOURCC_AVC1         0x41564331u
#define AVC_DESC_SIZE       92      /* the description before the avcC */
#define AVC_DESC_WIDTH      0x1c
#define AVC_DESC_HEIGHT     0x1e
#define AVC_DESC_AVCC_LEN   0x54

/*
 * the picture on the DSP's video port.  No "-fflags nobuffer" for the
 * decoder: with it ffmpeg (8.x) took the stream in and gave no pictures.
 */
#define VOUT_WIDTH          720
#define VOUT_HEIGHT         480
#define VOUT_BYTES          (VOUT_WIDTH * VOUT_HEIGHT * 2)
#define VOUT_DECODER \
    "ffmpeg -loglevel error -probesize 32 -analyzeduration 0 " \
    "-flags low_delay -f h264 -i pipe:0 " \
    "-vf scale=720:480 -pix_fmt uyvy422 -f rawvideo pipe:1"

struct CICDm642State {
    PCIDevice parent_obj;

    MemoryRegion bar0, bar1, bar2;
    GHashTable *pages;          /* page number -> 4 MiB of DSP memory */
    uint32_t hsr, hdcr, dspp;
    uint32_t bar_preset[2];
    qemu_irq irq;
    QEMUTimer answer;           /* the DSP's reply to an interrupt */
    QEMUTimer app_start;
    bool app_running;
    uint32_t msg_id;

    /* the player */
    bool playing;
    int cur_stream;             /* MRAE_SUB_VIDEO, MRAE_SUB_AUDIO, 0 */
    bool video_avc;
    int avc_stage;              /* 1 description, 2 avcC, 3 NAL units */
    unsigned avc_lensize;
    uint32_t avcc_len;
    unsigned video_w, video_h;
    GByteArray *vbuf;           /* video bytes not yet used */
    uint64_t video_bytes, audio_bytes, video_nals, packets;
    FILE *video_out;            /* CIC_DM642_VIDEO */
    /* the decoder: a child process and a thread reading its pictures */
    GPid dec_pid;
    int dec_in, dec_out;
    QemuThread dec_thread;
    bool dec_running;
    QemuMutex vout_lock;
    uint8_t *vout_frame;        /* the newest picture, VOUT_BYTES */
    uint8_t *vout_copy;         /* what cic_dm642_video_frame() hands out */
    uint64_t vout_serial, vout_taken;
    bool trace;
    unsigned log_left;
    uint64_t wr_bytes;          /* bytes written through BAR0 since the */
    uint32_t wr_lo, wr_hi;      /* last report, and their address range */
};

OBJECT_DECLARE_SIMPLE_TYPE(CICDm642State, CIC_DM642)

static void G_GNUC_PRINTF(2, 3) dm642_log(CICDm642State *s, const char *fmt,
                                          ...)
{
    va_list ap;

    if (!s->trace || !s->log_left) {
        return;
    }
    if (!--s->log_left) {
        fprintf(stderr, "[DM642] log limit reached\n");
        return;
    }
    va_start(ap, fmt);
    fprintf(stderr, "[DM642] ");
    vfprintf(stderr, fmt, ap);
    va_end(ap);
}

static void dm642_flush_writes(CICDm642State *s)
{
    if (s->wr_bytes) {
        /* once the application runs this is the queues' traffic */
        if (!s->app_running) {
            dm642_log(s, "memory written: %" PRIu64
                      " bytes in 0x%08x..0x%08x\n",
                      s->wr_bytes, s->wr_lo, s->wr_hi);
        }
        s->wr_bytes = 0;
    }
}

static uint8_t *dm642_page(CICDm642State *s, uint32_t addr, bool create)
{
    gpointer key = GUINT_TO_POINTER((addr >> DM642_PAGE_BITS) + 1);
    uint8_t *p = g_hash_table_lookup(s->pages, key);

    if (!p && create) {
        p = g_malloc0(DM642_PAGE_SIZE);
        g_hash_table_insert(s->pages, key, p);
    }
    return p;
}

/* DSP memory, little endian, for the board model and for this file */
uint32_t cic_dm642_mem_read(CICDm642State *s, uint32_t addr, unsigned size)
{
    uint8_t *p = dm642_page(s, addr, false);
    uint32_t off = addr & (DM642_PAGE_SIZE - 1);

    if (!p || off + size > DM642_PAGE_SIZE) {
        return 0;
    }
    return ldn_le_p(p + off, size);
}

void cic_dm642_mem_write(CICDm642State *s, uint32_t addr, uint32_t val,
                         unsigned size)
{
    uint8_t *p = dm642_page(s, addr, true);
    uint32_t off = addr & (DM642_PAGE_SIZE - 1);

    if (off + size <= DM642_PAGE_SIZE) {
        stn_le_p(p + off, size, val);
    }
}

static void dm642_update_irq(CICDm642State *s)
{
    bool level = (s->hsr & HSR_INTSRC) && !(s->hsr & HSR_INTAM);

    s->hsr = (s->hsr & ~HSR_INTAVAL) | (level ? HSR_INTAVAL : 0);
    qemu_set_irq(s->irq, level);
}

/* The DSP asks for the host's attention (RSTSRC.INTREQ on the real chip). */
void cic_dm642_raise_host_irq(CICDm642State *s)
{
    s->hsr |= HSR_INTSRC;
    dm642_update_irq(s);
}

/* One message to the host: header and nwords of data. */
static void dm642_send_flags(CICDm642State *s, uint32_t chan_class,
                             uint32_t id, uint32_t flags,
                             const uint32_t *data, unsigned nwords)
{
    uint32_t wr = cic_dm642_mem_read(s, LINK_Q_TO_HOST + Q_WRITE, 4);
    uint32_t rd = cic_dm642_mem_read(s, LINK_Q_TO_HOST + Q_READ, 4);
    uint32_t slot = LINK_Q_TO_HOST + Q_SLOTS + (wr % Q_NSLOTS) * Q_SLOT_SIZE;

    if (wr - rd >= Q_NSLOTS || (MSG_HDR_WORDS + nwords) * 4 > Q_SLOT_SIZE) {
        dm642_log(s, "message to the host dropped\n");
        return;
    }
    for (unsigned i = 0; i < Q_SLOT_SIZE; i += 4) {
        cic_dm642_mem_write(s, slot + i, 0, 4);
    }
    cic_dm642_mem_write(s, slot, chan_class, 4);
    cic_dm642_mem_write(s, slot + 4, id, 4);
    cic_dm642_mem_write(s, slot + 8, nwords * 4, 4);
    cic_dm642_mem_write(s, slot + 12, flags, 4);
    for (unsigned i = 0; i < nwords; i++) {
        cic_dm642_mem_write(s, slot + (MSG_HDR_WORDS + i) * 4, data[i], 4);
    }
    cic_dm642_mem_write(s, LINK_Q_TO_HOST + Q_WRITE, wr + 1, 4);
    cic_dm642_raise_host_irq(s);
}

static void dm642_send(CICDm642State *s, uint32_t chan_class, uint32_t id,
                       const uint32_t *data, unsigned nwords)
{
    dm642_send_flags(s, chan_class, id, 0, data, nwords);
}

/* The host's memory, as the DSP reaches it as PCI master. */
static bool dm642_host_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (address_space_read(&address_space_memory, addr,
                           MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK) {
        return true;
    }
    /* the DDR's 32-bit PCI view, where the board model has it lower */
    return addr >= 0x40000000u &&
           address_space_read(&address_space_memory, addr - 0x40000000u,
                              MEMTXATTRS_UNSPECIFIED, buf, len) == MEMTX_OK;
}

/* A block to the video software: id and payload words, with its sum. */
static void dm642_avp_block(CICDm642State *s, uint32_t channel, unsigned id,
                            const uint32_t *payload, unsigned nwords)
{
    uint32_t b[32] = { 0xffff0000u, AVP_BLOCK_MAGIC | id << 16,
                       2 | (nwords * 4) << 16 };
    uint32_t sum = 0;

    nwords = MIN(nwords, ARRAY_SIZE(b) - 4);
    b[2] = 2 | (nwords * 4) << 16;
    for (unsigned i = 0; i < nwords; i++) {
        b[3 + i] = payload[i];
    }
    for (unsigned i = 0; i < 3 + nwords; i++) {
        sum += b[i];
    }
    b[3 + nwords] = sum;
    dm642_send(s, MSG_CLASS_COMMAND | channel, ++s->msg_id, b, 4 + nwords);
}

static void dm642_avp_event(CICDm642State *s, uint32_t event, uint32_t code,
                            uint32_t pts)
{
    const uint32_t payload[3] = { event, code, pts };

    dm642_avp_block(s, VID_CH_COMMAND, AVP_EVENT, payload, 3);
}

/*
 * Text on the debug channel.  The real firmware's wording is known for a
 * few lines only (the video software waits for none of them); the layout
 * of the block around the text is a guess.
 */
static void dm642_avp_text(CICDm642State *s, const char *text)
{
    uint32_t payload[24] = { 0 };

    strncpy((char *)&payload[1], text, sizeof(payload) - 5);
    for (unsigned i = 1; i < ARRAY_SIZE(payload); i++) {
        payload[i] = le32_to_cpu(payload[i]);
    }
    dm642_avp_block(s, VID_CH_DEBUG, AVP_SET_DEBUG_LEVEL, payload,
                    1 + (strlen(text) + 4) / 4);
}

/* The decoder's pictures, one after the other, until it closes its end. */
static void *dm642_decoder_thread(void *opaque)
{
    CICDm642State *s = opaque;
    g_autofree uint8_t *buf = g_malloc(VOUT_BYTES);
    int fd = s->dec_out;

    for (;;) {
        size_t have = 0;

        while (have < VOUT_BYTES) {
            ssize_t n = read(fd, buf + have, VOUT_BYTES - have);

            if (n < 0 && errno == EINTR) {
                continue;
            }
            if (n <= 0) {
                return NULL;
            }
            have += n;
        }
        qemu_mutex_lock(&s->vout_lock);
        memcpy(s->vout_frame, buf, VOUT_BYTES);
        s->vout_serial++;
        qemu_mutex_unlock(&s->vout_lock);
    }
}

static void dm642_video_close(CICDm642State *s)
{
    if (s->video_out) {
        fclose(s->video_out);
        s->video_out = NULL;
    }
    if (s->dec_running) {
        close(s->dec_in);       /* the decoder ends at the end of its input */
        qemu_thread_join(&s->dec_thread);
        close(s->dec_out);
        g_spawn_close_pid(s->dec_pid);
        s->dec_running = false;
    }
    qemu_mutex_lock(&s->vout_lock);
    s->vout_serial = s->vout_taken = 0;
    qemu_mutex_unlock(&s->vout_lock);
}

/* A new stream: the file that keeps it, if asked for, and the decoder. */
static void dm642_video_open(CICDm642State *s)
{
    const char *to = getenv("CIC_DM642_VIDEO");
    const char *cmd = getenv("CIC_DM642_DECODER") ?: VOUT_DECODER;
    g_auto(GStrv) argv = NULL;
    g_autoptr(GError) err = NULL;

    dm642_video_close(s);
    if (to && *to) {
        s->video_out = fopen(to, "wb");
        if (!s->video_out) {
            fprintf(stderr, "[DM642] cannot write %s: %s\n", to,
                    strerror(errno));
        }
    }
    if (!*cmd) {
        return;
    }
    if (!g_shell_parse_argv(cmd, NULL, &argv, &err) ||
        !g_spawn_async_with_pipes(NULL, argv, NULL, G_SPAWN_SEARCH_PATH,
                                  NULL, NULL, &s->dec_pid, &s->dec_in,
                                  &s->dec_out, NULL, &err)) {
        fprintf(stderr, "[DM642] no video decoder (%s): %s\n", cmd,
                err->message);
        return;
    }
    s->dec_running = true;
    qemu_thread_create(&s->dec_thread, "dm642-video", dm642_decoder_thread,
                       s, QEMU_THREAD_JOINABLE);
}

/*
 * The picture on the DSP's video port: 720x480, two bytes a pixel in the
 * order Cb Y Cr Y.  False while there is none (not playing, or nothing
 * decoded yet).  The pointer is good until the next call.
 */
bool cic_dm642_video_frame(void *opaque, const uint8_t **frame, int *width,
                           int *height)
{
    CICDm642State *s = opaque;
    bool have;

    qemu_mutex_lock(&s->vout_lock);
    have = s->playing && s->vout_serial;
    if (have && s->vout_taken != s->vout_serial) {
        memcpy(s->vout_copy, s->vout_frame, VOUT_BYTES);
        s->vout_taken = s->vout_serial;
    }
    qemu_mutex_unlock(&s->vout_lock);
    *frame = s->vout_copy;
    *width = VOUT_WIDTH;
    *height = VOUT_HEIGHT;
    return have;
}

static void dm642_decoder_write(CICDm642State *s, const uint8_t *p, size_t n)
{
    while (n && s->dec_running) {
        ssize_t w = write(s->dec_in, p, n);

        if (w < 0 && errno == EINTR) {
            continue;
        }
        if (w <= 0) {
            dm642_log(s, "video: the decoder went away\n");
            close(s->dec_in);
            qemu_thread_join(&s->dec_thread);
            close(s->dec_out);
            g_spawn_close_pid(s->dec_pid);
            s->dec_running = false;
            return;
        }
        p += w;
        n -= w;
    }
}

static void dm642_video_nal(CICDm642State *s, const uint8_t *nal, size_t len)
{
    static const uint8_t start[4] = { 0, 0, 0, 1 };

    s->video_nals++;
    if (s->video_out) {
        fwrite(start, 1, 4, s->video_out);
        fwrite(nal, 1, len, s->video_out);
        fflush(s->video_out);
    }
    dm642_decoder_write(s, start, 4);
    dm642_decoder_write(s, nal, len);
}

/* SPS and PPS out of the avcC; false if it is not one. */
static bool dm642_video_avcc(CICDm642State *s, const uint8_t *p, size_t len)
{
    size_t off = 5;

    if (len < 7 || p[0] != 1) {
        return false;
    }
    s->avc_lensize = (p[4] & 3) + 1;
    for (int set = 0; set < 2; set++) {
        unsigned count;

        if (off >= len) {
            return false;
        }
        count = set ? p[off] : p[off] & 0x1f;
        off++;
        while (count--) {
            size_t n;

            if (off + 2 > len) {
                return false;
            }
            n = p[off] << 8 | p[off + 1];
            off += 2;
            if (off + n > len) {
                return false;
            }
            dm642_video_nal(s, p + off, n);
            off += n;
        }
    }
    return true;
}

/* Use what has come in of the video stream so far. */
static void dm642_video_parse(CICDm642State *s)
{
    GByteArray *v = s->vbuf;
    size_t off = 0;

    for (;;) {
        const uint8_t *p = v->data + off;
        size_t left = v->len - off;

        if (s->avc_stage == 1) {
            if (left < AVC_DESC_SIZE) {
                break;
            }
            s->video_w = lduw_le_p(p + AVC_DESC_WIDTH);
            s->video_h = lduw_le_p(p + AVC_DESC_HEIGHT);
            s->avcc_len = ldl_le_p(p + AVC_DESC_AVCC_LEN);
            dm642_log(s, "video: H.264 %ux%u, avcC of %u bytes\n",
                      s->video_w, s->video_h, s->avcc_len);
            off += AVC_DESC_SIZE;
            s->avc_stage = s->avcc_len && s->avcc_len < 0x8000 ? 2 : 0;
        } else if (s->avc_stage == 2) {
            if (left < s->avcc_len) {
                break;
            }
            if (!dm642_video_avcc(s, p, s->avcc_len)) {
                dm642_log(s, "video: avcC not understood\n");
                s->avc_stage = 0;
                continue;
            }
            off += s->avcc_len;
            s->avc_stage = 3;
        } else if (s->avc_stage == 3) {
            uint32_t n = 0;

            if (left < s->avc_lensize) {
                break;
            }
            for (unsigned i = 0; i < s->avc_lensize; i++) {
                n = n << 8 | p[i];
            }
            if (n > (4u << 20)) {
                dm642_log(s, "video: NAL unit of %u bytes, stream lost\n", n);
                s->avc_stage = 0;
                continue;
            }
            if (left < s->avc_lensize + n) {
                break;
            }
            dm642_video_nal(s, p + s->avc_lensize, n);
            off += s->avc_lensize + n;
        } else {
            /* not a format this model takes apart */
            off = v->len;
            break;
        }
    }
    g_byte_array_remove_range(v, 0, off);
}

/* One stream buffer of the video software. */
static void dm642_packet(CICDm642State *s, const uint8_t *pkt, uint32_t len)
{
    const uint8_t *t = pkt + PKT_TABLE;
    uint32_t used, dlen;

    if (len < PKT_SIZE || memcmp(pkt, "MPEG", 4)) {
        dm642_log(s, "stream: %u bytes, not a packet\n", len);
        return;
    }
    dlen = ldl_le_p(pkt + 4);
    used = MIN(ldl_le_p(t + PKT_T_USED), PKT_MAX_ENTRIES);
    s->packets++;
    if (s->packets <= 3 || s->packets % 200 == 0) {
        dm642_log(s, "stream: packet %" PRIu64 " (serial %u): %u entries, "
                  "%u data bytes\n", s->packets, ldl_le_p(t + PKT_T_SERIAL),
                  used, dlen);
    }
    for (uint32_t i = 0; i < used; i++) {
        uint32_t value = ldl_le_p(t + PKT_T_ENTRIES + i * 8);
        uint32_t tag = ldl_le_p(t + PKT_T_ENTRIES + i * 8 + 4);

        if (tag & MRAE_PROPERTY) {
            unsigned type = (tag >> 24) & 0x7f;
            unsigned sub = tag & 0xffffff;

            if (s->packets <= 3) {
                dm642_log(s, "stream:   property %u/%u = 0x%x\n", type, sub,
                          value);
            }
            if (type == MRAE_STREAM && sub == MRAE_SUB_VIDEO) {
                s->cur_stream = MRAE_SUB_VIDEO;
            } else if (type == MRAE_STREAM && sub == MRAE_SUB_AUDIO) {
                s->cur_stream = MRAE_SUB_AUDIO;
            } else if (type == MRAE_STREAM && sub == MRAE_SUB_FOURCC &&
                       s->cur_stream == MRAE_SUB_VIDEO) {
                s->video_avc = value == FOURCC_AVC1;
            } else if (type == MRAE_CONFIG &&
                       s->cur_stream == MRAE_SUB_VIDEO && s->video_avc) {
                /* a new description: what is left of the old one goes */
                g_byte_array_set_size(s->vbuf, 0);
                s->avc_stage = 1;
            }
        } else if (value <= PKT_DATA_MAX && tag <= PKT_DATA_MAX - value) {
            if (s->cur_stream == MRAE_SUB_VIDEO) {
                s->video_bytes += tag;
                g_byte_array_append(s->vbuf, pkt + PKT_DATA + value, tag);
                dm642_video_parse(s);
            } else if (s->cur_stream == MRAE_SUB_AUDIO) {
                s->audio_bytes += tag;
            }
        }
    }
}

/* Buffers of the host's memory on a stream channel. */
static void dm642_stream_message(CICDm642State *s, const uint32_t *w)
{
    uint32_t back[4 + STREAM_MAX_RANGES * 3];
    unsigned n = MIN(w[6], STREAM_MAX_RANGES);

    if (w[4] == STREAM_DATA) {
        g_autofree uint8_t *pkt = g_malloc0(PKT_SIZE);
        uint32_t len = 0;

        for (unsigned i = 0; i < n; i++) {
            uint32_t addr = w[8 + i * 3], size = w[9 + i * 3];

            if (s->packets < 3) {
                dm642_log(s, "stream: range %u at 0x%08x, %u bytes "
                          "(third word 0x%x)\n", i, addr, size,
                          w[10 + i * 3]);
            }
            if (size > PKT_SIZE - len ||
                !dm642_host_read(addr, pkt + len, size)) {
                dm642_log(s, "stream: cannot read 0x%08x+%u\n", addr, size);
                break;
            }
            len += size;
        }
        dm642_packet(s, pkt, len);
    } else if (w[4] != STREAM_PROVIDE) {
        dm642_log(s, "stream: unknown request %u\n", w[4]);
        return;
    } else {
        return;         /* empty buffers for data from the DSP: none */
    }
    /* hand the buffers back, which is what the sender waits for */
    back[0] = STREAM_RETURN;
    back[1] = w[5];
    back[2] = n;
    back[3] = w[7];
    memcpy(&back[4], &w[8], n * 3 * sizeof(uint32_t));
    memset(&back[4 + n * 3], 0, (STREAM_MAX_RANGES - n) * 3 * 4);
    dm642_send_flags(s, w[0], w[1], MSG_FLAG_BUFFERS, back,
                     ARRAY_SIZE(back));
}

/* A block of the video software on its command channel. */
static void dm642_command_message(CICDm642State *s, const uint32_t *w,
                                  uint32_t len)
{
    unsigned id = w[5] >> 16;
    unsigned plen = w[6] >> 16;

    if (len < 16 || (w[5] & 0xff) != AVP_BLOCK_MAGIC) {
        return;
    }
    switch (id) {
    case AVP_START:
        s->playing = true;
        s->cur_stream = 0;
        s->video_avc = false;
        s->avc_stage = 0;
        s->video_bytes = s->audio_bytes = s->video_nals = s->packets = 0;
        g_byte_array_set_size(s->vbuf, 0);
        dm642_video_open(s);
        dm642_log(s, "player: start\n");
        dm642_avp_event(s, AVP_EVENT_STARTED, 0, 0);
        dm642_avp_text(s, "AVPipeReady");
        dm642_avp_text(s, "StartRefClk");
        break;
    case AVP_STOP:
        dm642_log(s, "player: stop after %" PRIu64 " packets, video %"
                  PRIu64 " bytes in %" PRIu64 " NAL units, audio %" PRIu64
                  " bytes\n", s->packets, s->video_bytes, s->video_nals,
                  s->audio_bytes);
        s->playing = false;
        dm642_video_close(s);
        dm642_avp_event(s, AVP_EVENT_STOPPED, 0, 0);
        break;
    case AVP_GET_BIN_INFO:
        dm642_avp_text(s, "DM642 stand-in (QEMU), no firmware running");
        break;
    default:
        dm642_log(s, "player: command 0x%02x, %u bytes: 0x%08x\n", id, plen,
                  plen ? w[7] : 0);
        break;
    }
}

static void dm642_host_message(CICDm642State *s, uint32_t slot)
{
    uint32_t w[Q_SLOT_SIZE / 4];
    uint32_t len, chan_class, channel;

    for (unsigned i = 0; i < ARRAY_SIZE(w); i++) {
        w[i] = cic_dm642_mem_read(s, slot + i * 4, 4);
    }
    len = MIN(w[2], Q_SLOT_SIZE - MSG_HDR_WORDS * 4);
    chan_class = w[0] & MSG_CLASS_MASK;
    channel = w[0] & ~MSG_CLASS_MASK;
    if (s->trace && s->log_left && chan_class != MSG_CLASS_STREAM) {
        fprintf(stderr, "[DM642] from host: 0x%08x id %u len %u flags %u:",
                w[0], w[1], w[2], w[3]);
        for (unsigned i = 0; i < MIN((len + 3) / 4, 24); i++) {
            fprintf(stderr, " %08x", w[MSG_HDR_WORDS + i]);
        }
        fprintf(stderr, "\n");
        s->log_left--;
    }
    if (chan_class == MSG_CLASS_INTERNAL && channel == LINK_CH_ADMIN) {
        if (w[4] == ADMIN_VERSION) {
            const uint32_t version[5] = { ADMIN_VERSION, LINK_VERSION_MAJOR };
            const uint32_t channels[2 + 3 * 3] = {
                ADMIN_ADDCHANNEL, 3,
                VID_CH_COMMAND, MSG_CLASS_COMMAND, LINK_CH_PRIORITY,
                VID_CH_DEBUG, MSG_CLASS_COMMAND, LINK_CH_PRIORITY,
                VID_CH_STREAM, MSG_CLASS_STREAM, LINK_CH_PRIORITY,
            };

            dm642_send(s, w[0], w[1], version, ARRAY_SIZE(version));
            dm642_send(s, w[0], ++s->msg_id, channels, ARRAY_SIZE(channels));
        } else if (w[4] == ADMIN_DRAIN) {
            const uint32_t done[2] = { ADMIN_DRAIN_DONE, w[5] };

            dm642_send(s, w[0], w[1], done, ARRAY_SIZE(done));
        }
    } else if (chan_class == MSG_CLASS_STREAM && (w[3] & MSG_FLAG_BUFFERS)) {
        dm642_stream_message(s, w);
    } else if (chan_class == MSG_CLASS_COMMAND && channel == VID_CH_COMMAND) {
        dm642_command_message(s, w, len);
    }
}

/*
 * The host interrupted the DSP (HDCR.DSPINT): the start of the boot
 * loader, which answers with an interrupt of its own, or, once the
 * application runs, new messages in the queue to the DSP.
 */
static void dm642_answer(void *opaque)
{
    CICDm642State *s = opaque;
    uint32_t wr, rd;

    if (!s->app_running) {
        dm642_log(s, "boot loader: interrupt to the host\n");
        cic_dm642_raise_host_irq(s);
        return;
    }
    wr = cic_dm642_mem_read(s, LINK_Q_TO_DSP + Q_WRITE, 4);
    rd = cic_dm642_mem_read(s, LINK_Q_TO_DSP + Q_READ, 4);
    while (rd != wr && wr - rd <= Q_NSLOTS) {
        dm642_host_message(s, LINK_Q_TO_DSP + Q_SLOTS +
                              (rd % Q_NSLOTS) * Q_SLOT_SIZE);
        cic_dm642_mem_write(s, LINK_Q_TO_DSP + Q_READ, ++rd, 4);
    }
}

/* The loader was given the entry point: the application comes up. */
static void dm642_app_start(void *opaque)
{
    CICDm642State *s = opaque;

    for (uint32_t a = 0; a < Q_SLOTS; a += 4) {
        cic_dm642_mem_write(s, LINK_Q_TO_HOST + a, 0, 4);
        cic_dm642_mem_write(s, LINK_Q_TO_DSP + a, 0, 4);
    }
    cic_dm642_mem_write(s, LINK_AREA + 0, LINK_Q_TO_HOST, 4);
    cic_dm642_mem_write(s, LINK_AREA + 4, LINK_Q_TO_DSP, 4);
    cic_dm642_mem_write(s, LINK_AREA + 8, 0, 4);
    cic_dm642_mem_write(s, LINK_AREA + 12, 0, 4);
    cic_dm642_mem_write(s, APP_LINK_PTR, LINK_AREA, 4);
    cic_dm642_mem_write(s, APP_ALIVE, APP_ALIVE_MAGIC, 4);
    s->app_running = true;
    dm642_log(s, "application started (entry 0x%08x)\n",
              cic_dm642_mem_read(s, LDR_COMMAND, 4));
}

static uint64_t dm642_hostreg_read(CICDm642State *s, unsigned reg)
{
    switch (reg) {
    case HSR:   return s->hsr;
    case HDCR:  return HDCR_PCIBOOT;    /* boot-mode pins: boot from PCI */
    case DSPP:  return s->dspp;
    default:    return 0;
    }
}

static void dm642_hostreg_write(CICDm642State *s, unsigned reg, uint32_t val)
{
    dm642_flush_writes(s);
    switch (reg) {
    case HSR:
        /* INTSRC is cleared by writing a one; INTAM is a plain bit */
        if (val & HSR_INTSRC) {
            s->hsr &= ~HSR_INTSRC;
        }
        s->hsr = (s->hsr & ~HSR_INTAM) | (val & HSR_INTAM);
        if (!s->app_running) {
            dm642_log(s, "HSR <- 0x%x (now 0x%x)\n", val, s->hsr);
        }
        dm642_update_irq(s);
        break;
    case HDCR:
        if (!s->app_running || val != HDCR_DSPINT) {
            dm642_log(s, "HDCR <- 0x%x%s%s%s\n", val,
                      val & HDCR_WARMRESET ? " warm-reset" : "",
                      val & HDCR_DSPINT ? " dsp-interrupt" : "",
                      val & HDCR_PCIBOOT ? " pci-boot" : "");
        }
        s->hdcr = val;
        if (val & HDCR_WARMRESET) {
            s->app_running = false;
            s->playing = false;
            dm642_video_close(s);
            timer_del(&s->app_start);
            timer_del(&s->answer);
        }
        if (val & HDCR_DSPINT) {
            timer_mod(&s->answer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 2);
        }
        break;
    case DSPP:
        s->dspp = val & 0x3ff;
        if (!s->app_running) {
            dm642_log(s, "DSPP <- 0x%x (window at 0x%08x)\n", val,
                      s->dspp << DM642_PAGE_BITS);
        }
        break;
    }
}

static uint64_t dm642_bar0_read(void *opaque, hwaddr addr, unsigned size)
{
    CICDm642State *s = opaque;
    uint32_t a = (s->dspp << DM642_PAGE_BITS) | addr;
    uint32_t v = cic_dm642_mem_read(s, a, size);

    dm642_flush_writes(s);
    if (!s->app_running) {
        dm642_log(s, "read%u 0x%08x -> 0x%x\n", size, a, v);
    }
    return v;
}

static void dm642_bar0_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    CICDm642State *s = opaque;
    uint32_t a = (s->dspp << DM642_PAGE_BITS) | addr;

    cic_dm642_mem_write(s, a, val, size);
    if (a == LDR_COMMAND && size == 4 && val && !s->app_running) {
        timer_mod(&s->app_start,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 30);
    }
    if (!s->wr_bytes || a != s->wr_hi) {
        dm642_flush_writes(s);
        s->wr_lo = a;
    }
    s->wr_bytes += size;
    s->wr_hi = a + size;
}

static const MemoryRegionOps dm642_bar0_ops = {
    .read = dm642_bar0_read,
    .write = dm642_bar0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static uint64_t dm642_bar1_read(void *opaque, hwaddr addr, unsigned size)
{
    CICDm642State *s = opaque;
    uint64_t v;

    if (addr >= DM642_HOSTREGS && addr < DM642_HOSTREGS + 0x10) {
        unsigned shift = (addr & 3) * 8;

        v = dm642_hostreg_read(s, (addr - DM642_HOSTREGS) & ~3u) >> shift;
    } else {
        v = cic_dm642_mem_read(s, DM642_BAR1_BASE + addr, size);
    }
    dm642_flush_writes(s);
    dm642_log(s, "reg read%u 0x%08x -> 0x%" PRIx64 "\n", size,
              DM642_BAR1_BASE + (uint32_t)addr, v);
    return v;
}

static void dm642_bar1_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    CICDm642State *s = opaque;

    if (addr >= DM642_HOSTREGS && addr < DM642_HOSTREGS + 0x10) {
        dm642_hostreg_write(s, (addr - DM642_HOSTREGS) & ~3u,
                            val << ((addr & 3) * 8));
        return;
    }
    dm642_flush_writes(s);
    dm642_log(s, "reg write%u 0x%08x <- 0x%" PRIx64 "\n", size,
              DM642_BAR1_BASE + (uint32_t)addr, val);
    cic_dm642_mem_write(s, DM642_BAR1_BASE + addr, val, size);
}

static const MemoryRegionOps dm642_bar1_ops = {
    .read = dm642_bar1_read,
    .write = dm642_bar1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static uint64_t dm642_bar2_read(void *opaque, hwaddr addr, unsigned size)
{
    CICDm642State *s = opaque;
    uint64_t v = dm642_hostreg_read(s, addr & ~3u) >> ((addr & 3) * 8);

    dm642_log(s, "io read%u 0x%x -> 0x%" PRIx64 "\n", size,
              (unsigned)addr, v);
    return v;
}

static void dm642_bar2_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    dm642_hostreg_write(opaque, addr & ~3u, val << ((addr & 3) * 8));
}

static const MemoryRegionOps dm642_bar2_ops = {
    .read = dm642_bar2_read,
    .write = dm642_bar2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void dm642_config_write(PCIDevice *dev, uint32_t addr, uint32_t val,
                               int len)
{
    CICDm642State *s = CIC_DM642(dev);

    if (addr == PCI_COMMAND) {
        val |= PCI_COMMAND_MEMORY | PCI_COMMAND_IO;
    }
    /* firmware-style placement: keep the addresses, answer size probes */
    if (len == 4 && val != 0xffffffff) {
        if (addr == PCI_BASE_ADDRESS_0 && s->bar_preset[0]) {
            val = s->bar_preset[0];
        }
        if (addr == PCI_BASE_ADDRESS_1 && s->bar_preset[1]) {
            val = s->bar_preset[1];
        }
    }
    pci_default_write_config(dev, addr, val, len);
}

static void dm642_reset_exit(Object *obj, ResetType type)
{
    CICDm642State *s = CIC_DM642(obj);
    PCIDevice *d = PCI_DEVICE(obj);

    s->hsr = HSR_INTAM;
    s->hdcr = s->dspp = 0;
    s->app_running = false;
    timer_del(&s->app_start);
    timer_del(&s->answer);
    g_hash_table_remove_all(s->pages);
    for (int i = 0; i < 2; i++) {
        if (s->bar_preset[i]) {
            pci_default_write_config(d, PCI_BASE_ADDRESS_0 + 4 * i,
                                     s->bar_preset[i], 4);
        }
    }
    pci_default_write_config(d, PCI_COMMAND,
                             PCI_COMMAND_MEMORY | PCI_COMMAND_IO, 2);
    dm642_update_irq(s);
}

void cic_dm642_setup(PCIDevice *dev, uint32_t bar0, uint32_t bar1,
                     qemu_irq irq)
{
    CICDm642State *s = CIC_DM642(dev);

    s->bar_preset[0] = bar0;
    s->bar_preset[1] = bar1;
    s->irq = irq;
}

static void dm642_realize(PCIDevice *dev, Error **errp)
{
    CICDm642State *s = CIC_DM642(dev);

    s->pages = g_hash_table_new_full(g_direct_hash, g_direct_equal, NULL,
                                     g_free);
    s->vbuf = g_byte_array_new();
    qemu_mutex_init(&s->vout_lock);
    s->vout_frame = g_malloc0(VOUT_BYTES);
    s->vout_copy = g_malloc0(VOUT_BYTES);
    s->trace = getenv("CIC_DM642_TRACE") != NULL;
    s->log_left = getenv("CIC_DM642_TRACE") ?
                  strtoul(getenv("CIC_DM642_TRACE"), NULL, 0) : 0;
    if (s->trace && s->log_left < 2) {
        s->log_left = 4000;
    }
    timer_init_ms(&s->answer, QEMU_CLOCK_VIRTUAL, dm642_answer, s);
    timer_init_ms(&s->app_start, QEMU_CLOCK_VIRTUAL, dm642_app_start, s);
    memory_region_init_io(&s->bar0, OBJECT(dev), &dm642_bar0_ops, s,
                          "dm642-window", DM642_PAGE_SIZE);
    memory_region_init_io(&s->bar1, OBJECT(dev), &dm642_bar1_ops, s,
                          "dm642-regs", DM642_BAR1_SIZE);
    memory_region_init_io(&s->bar2, OBJECT(dev), &dm642_bar2_ops, s,
                          "dm642-io", 16);
    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->bar0);
    pci_register_bar(dev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar1);
    pci_register_bar(dev, 2, PCI_BASE_ADDRESS_SPACE_IO, &s->bar2);
    pci_set_byte(&dev->config[PCI_INTERRUPT_PIN], 1);
}

static void dm642_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->vendor_id = 0x104c;              /* Texas Instruments */
    k->device_id = 0x9065;              /* TMS320DM642 */
    /* what dspipc-dm642.so accepts (it also takes zero) */
    k->subsystem_vendor_id = 0x1652;
    k->subsystem_id = 0x0642;
    k->class_id = PCI_CLASS_OTHERS;
    k->realize = dm642_realize;
    k->config_write = dm642_config_write;
    rc->phases.exit = dm642_reset_exit;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo dm642_info = {
    .name          = TYPE_CIC_DM642,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(CICDm642State),
    .class_init    = dm642_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void dm642_register_types(void)
{
    type_register_static(&dm642_info);
}

type_init(dm642_register_types)
