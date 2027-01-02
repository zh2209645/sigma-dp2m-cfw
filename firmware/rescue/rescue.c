/* SPDX-License-Identifier: GPL-2.0-or-later */
/* NAND dump: calibration -> M6MCAL.BIN, all of the chip -> M6MNAND.BIN, NOR of a live M5 -> M5NOR.BIN
 * reads NAND & NOR only, the SD card is the only thing written; host side is crates/dp2m/src/rescue.rs & nand.rs */
#include <stdint.h>

#include "applet.h"

typedef int32_t (*fn_t)(uint32_t, uint32_t, uint32_t, uint32_t);
typedef int32_t (*page_t)(uint32_t block, uint32_t page, uint32_t pages, void *dst, void *spare);

/* stock entry points; nothing here writes NAND or NOR
 * nand_read is the plain FTL read: the wrapper stock uses rewrites the primary copy when it can't be read
 * nand_raw & nand_page are below the FTL, by physical block. the 2nd one has the spare bytes as well, stock never calls it */
struct model {
    uint32_t id;
    uint32_t nand_dev, chip, link_users, csio_lock;            /* data */
    uint32_t sem_get, sem_put, nand_read, nand_raw, nand_page; /* ARM */
    uint32_t create, write, m5_busy, link_get, link_put, nor_dump; /* Thumb */
};

static const struct model models[3] = {
    { 1u, 0xA07AFBE4u, 0xA09798F8u, 0xA07AFAB6u, 0xA07F3F10u, 0xA0073830u, 0xA0073170u, 0xA012CDE0u, 0xA012C2E0u, 0xA012C4C8u,
      0xA01115F1u, 0xA0111505u, 0xA001D705u, 0xA001D5EFu, 0xA001D57Du, 0xA001E6F7u },
    { 2u, 0xA07AF494u, 0xA0979290u, 0xA07AF366u, 0xA07F37C0u, 0xA007361Cu, 0xA0072F5Cu, 0xA012CBC8u, 0xA012C0C8u, 0xA012C2B0u,
      0xA01113D9u, 0xA01112EDu, 0xA001D535u, 0xA001D41Fu, 0xA001D3ADu, 0xA001E527u },
    { 3u, 0xA07AFFC4u, 0xA097BF18u, 0xA07AFE96u, 0xA07F42F0u, 0xA0073B38u, 0xA0073478u, 0xA012D0E8u, 0xA012C5E8u, 0xA012C7D0u,
      0xA01118F9u, 0xA011180Du, 0xA001D9E9u, 0xA001D8D3u, 0xA001D861u, 0xA001E9DBu },
};

#define SEC      512u
#define CHUNK    128u         /* sectors */
#define NAND_SEC 0x4E00u      /* end of bank 3's second copy */
#define NOR_BUF  0xA53132C0u  /* stock's own target for the NOR dump */
#define NOR_LEN  0x800000u
#define NOR_VA   0x00040000u  /* first byte of the dump */
#define NOR_CAM  0x00100000u
#define NOR_ADJ  0x00806000u
#define SEM_FS   0xEu         /* stock holds it around every NAND & SD access */
#define SEM_POWER 0x16u       /* the link task keeps it for as long as the M5's busy line is up */

#define PAGES    64u          /* a block */
#define DATA     2048u
#define PAGE     (DATA + 64u)
#define BLOCK    (PAGES * PAGE) /* in M6MNAND.BIN, 264 sectors */
#define COPIES   3u
#define COPY_LEN 148u         /* blocks from 1 on, same as in install.c */

struct region { uint32_t bank, copy, sec, cnt; };
static const struct region regions[8] = {
    { 0u, 0u, 0x0000u, 0x0004u }, { 0u, 1u, 0x0100u, 0x0004u },
    { 1u, 0u, 0x0200u, 0x0010u }, { 1u, 1u, 0x0300u, 0x0010u },
    { 2u, 0u, 0x0400u, 0x1C00u }, { 2u, 1u, 0x2000u, 0x1C00u },
    { 3u, 0u, 0x3C00u, 0x0900u }, { 3u, 1u, 0x4500u, 0x0900u },
};

/* last 512 B of M6MCAL.BIN */
struct trailer {
    uint32_t magic, ver, model, data_len, data_crc, n;
    struct { uint32_t bank, copy, sec, cnt, bad, crc; } r[8];
    uint32_t pad[128 - 6 - 48];
};
_Static_assert(sizeof(struct trailer) == SEC, "trailer is one sector");

/* & of M6MNAND.BIN. what's in front of it is what a programmer reads, but w/ the bit errors fixed (not in the spare)
 * & 0xFF for a sector that can't be read */
#define BAD_MAX  120u
struct raw_trailer {
    uint32_t magic, ver, model, blocks, page, data_crc;
    uint32_t n;              /* pages that can't be read, in blocks that aren't marked bad */
    uint32_t bad[BAD_MAX];   /* the first ones, block * 64 + page */
    uint32_t pad[128 - 7 - BAD_MAX];
};
_Static_assert(sizeof(struct raw_trailer) == SEC, "trailer is one sector");

enum { S_START, S_NAND, S_NAND_VERIFY, S_RAW, S_RAW_VERIFY, S_ASK_M5, S_M5_WAIT, S_M5_DUMP, S_COMPARE, S_NOR, S_NOR_VERIFY, S_END };

static uint8_t  buf[BLOCK] __attribute__((aligned(32)));
static struct trailer tr __attribute__((aligned(32)));
static struct raw_trailer raw __attribute__((aligned(32)));
static uint32_t crc_tab[256];
static struct {
    const struct dp2m_app_api *api;
    const struct model *m;
    const char *err;
    int32_t  err_rc, fd;
    uint32_t state, prev, sec, crc, file_crc, idle;
    uint32_t cam_len, cam_diff, adj_diff;
    uint32_t blocks, marked;
    uint32_t copy, found, m6m_crc; /* what the camera starts from, blocks of it seen so far */
    uint16_t list[64];
    uint32_t t0, dbg[6];
    uint8_t  linked, nand_ok, raw_ok, nor_ok;
} g;

#include "app.h"

static int32_t call(uint32_t va, uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
    return ((fn_t)(uintptr_t)va)(a, b, c, d);
}

static inline void dcache_sync(void) {
    __asm__ volatile("svc #10" ::: "lr", "memory");
}

static uint32_t crc32(uint32_t crc, const uint8_t *p, uint32_t n) {
    crc = ~crc;
    while (n--) crc = crc_tab[(crc ^ *p++) & 0xFFu] ^ (crc >> 8);
    return ~crc;
}

/* every function has to start with stock's own code or the camera isn't one we know */
static const struct model *find_model(void) {
    for (uint32_t i = 0u; i < 3u; i++) {
        const struct model *m = &models[i];
        const uint32_t sig[][2] = {
            { m->sem_get, 0xE92D4070u },   { m->sem_put, 0xE92D4070u },
            { m->nand_read, 0xE92D4010u }, { m->nand_read + 4u, 0xE590C000u },
            { m->nand_raw, 0xE92D4FF7u },  { m->nand_raw + 4u, 0xE59F0274u },
            { m->nand_page, 0xE92D47FCu }, { m->nand_page + 4u, 0xE1A05000u },
        };
        const uint32_t sig16[][3] = {
            { m->create, 0xB570u, 0x0004u },   { m->write, 0xB5F8u, 0x0006u },    { m->m5_busy, 0x49DCu, 0x2000u },
            { m->link_get, 0xB51Cu, 0x2016u }, { m->link_put, 0x492Fu, 0xB510u }, { m->nor_dump, 0xB510u, 0x2140u },
        };
        uint32_t ok = 1u;
        for (uint32_t k = 0u; k < sizeof sig / sizeof sig[0]; k++)
            ok &= *(const volatile uint32_t *)(uintptr_t)sig[k][0] == sig[k][1];
        for (uint32_t k = 0u; k < sizeof sig16 / sizeof sig16[0]; k++) {
            const volatile uint16_t *h = (const volatile uint16_t *)(uintptr_t)(sig16[k][0] & ~1u);
            ok &= h[0] == sig16[k][1] && h[1] == sig16[k][2];
        }
        if (ok) return m;
    }
    return 0;
}

static void page(const char *title) {
    rect(0u, 0u, 640u, 480u, C_BG);
    uint32_t x = text(16u, 14u, "NAND DUMP R4", C_TXT);
    if (g.m) {
        x = text(x + 24u, 14u, "DP", C_DIM);
        x = dec(x, 14u, g.m->id, C_DIM);
        text(x, 14u, "M", C_DIM);
    }
    text(16u, 44u, title, C_WARN);
}

/* scale = (512 << 14) / total sectors */
static void bar(uint32_t scale) {
    uint32_t w = (g.sec * scale) >> 14;
    rect(64u, 90u, 512u, 16u, 0x333Fu);
    rect(64u, 90u, w > 512u ? 512u : w, 16u, C_OK);
}

static uint32_t copies_match(uint32_t bank) {
    return tr.r[2u * bank].crc == tr.r[2u * bank + 1u].crc && !tr.r[2u * bank].bad && !tr.r[2u * bank + 1u].bad;
}

static void nand_table(uint32_t y) {
    static const char *const name[4] = { "SETTINGS", "ADJUST", "CAMFILE", "CONVERTED" };
    text(16u, y, "BANK         COPY 1    COPY 2", C_DIM);
    for (uint32_t b = 0u; b < 4u; b++) {
        uint32_t yy = y + 22u * (b + 1u);
        text(16u, yy, name[b], C_TXT);
        for (uint32_t c = 0u; c < 2u; c++) {
            uint32_t bad = tr.r[2u * b + c].bad, x = 172u + 120u * c;
            if (bad) text(dec(x, yy, bad, C_ERR), yy, " BAD", C_ERR);
            else hex(x, yy, tr.r[2u * b + c].crc, 8u, C_TXT);
        }
        text(430u, yy, copies_match(b) ? "SAME" : "DIFFERENT", copies_match(b) ? C_OK : C_WARN);
    }
    if (g.cam_len) {
        uint32_t x = text(16u, y + 118u, "CAMFILE HEADER OK, ", C_OK);
        text(dec(x, y + 118u, g.cam_len, C_OK), y + 118u, " B", C_OK);
    } else {
        text(16u, y + 118u, "NO CAMFILE HEADER IN EITHER COPY", C_ERR);
    }
}

/* the copy the camera starts from. its CRC is the one of C7xFRM.bin from 0x20000 on */
static void chip_lines(uint32_t y) {
    uint32_t x = text(16u, y, "M6M", C_TXT);
    if (g.found == 64u) {
        x = dec(text(x + 24u, y, "STARTS FROM COPY ", C_TXT), y, g.copy, C_TXT);
        hex(text(x, y, ", CRC ", C_TXT), y, g.m6m_crc, 8u, C_OK);
    } else {
        text(x + 24u, y, "CAN'T TELL WHICH COPY IT STARTS FROM", C_ERR);
    }
    x = dec(text(16u, y + 22u, "NAND ", C_TXT), y + 22u, g.blocks, C_TXT);
    x = dec(text(x, y + 22u, " BLOCKS, ", C_TXT), y + 22u, g.marked, C_TXT);
    x = dec(text(x, y + 22u, " BAD, ", C_TXT), y + 22u, raw.n, raw.n ? C_ERR : C_TXT);
    text(x, y + 22u, " PAGES UNREADABLE", raw.n ? C_ERR : C_TXT);
}

/* what the M5 looks like from here: lock, users, 0x90001000 (bit 0 ready, 1 busy), +0x44, +0x28 (bit 2 power), ms */
static void look_m5(void) {
    g.dbg[0] = *(const volatile uint8_t *)(uintptr_t)g.m->csio_lock;
    g.dbg[1] = *(const volatile uint16_t *)(uintptr_t)g.m->link_users;
    g.dbg[2] = *(const volatile uint32_t *)0x90001000u;
    g.dbg[3] = *(const volatile uint32_t *)0x90001044u;
    g.dbg[4] = *(const volatile uint32_t *)0x90001028u;
    g.dbg[5] = g.t0 ? g.api->get_ms() - g.t0 : 0u;
}

static void m5_line(uint32_t y) {
    uint32_t x = hex(text(16u, y, "M5   ", C_DIM), y, g.dbg[0], 2u, C_DIM);
    x = hex(x + 12u, y, g.dbg[1], 2u, C_DIM);
    for (uint32_t i = 2u; i < 5u; i++) x = hex(x + 12u, y, g.dbg[i], 8u, C_DIM);
    if (g.dbg[5]) text(dec(x + 12u, y, g.dbg[5], C_DIM), y, " MS", C_DIM);
}

static void saved(uint32_t y, const char *name, uint32_t ok, const char *no, uint16_t col) {
    text(16u, y, name, C_TXT);
    text(172u, y, ok ? "SAVED & CHECKED" : no, ok ? C_OK : col);
}

static void draw(void) {
    uint32_t big = g.blocks > 1024u;
    switch (g.state) {
    case S_START:
        page("READS THE NAND, NOTHING IS FLASHED");
        text(16u, 90u, "WRITES 2 FILES TO THE CARD:", C_TXT);
        text(16u, 112u, "M6MCAL.BIN    10 MB  CALIBRATION & SETTINGS", C_TXT);
        text(16u, 134u, big ? "M6MNAND.BIN  277 MB  ALL OF THE CHIP" : "M6MNAND.BIN  139 MB  ALL OF THE CHIP", C_TXT);
        text(16u, 156u, "OLDER ONES ARE REPLACED.", C_TXT);
        text(16u, 200u, "TAKES SOME MINUTES. KEEP THE CARD & BATTERY IN.", C_TXT);
        text(16u, 430u, "OK: START     MENU: EXIT", C_WARN);
        break;
    case S_NAND:
        page("1/4 CALIBRATION -> M6MCAL.BIN");
        bar(420u);
        break;
    case S_NAND_VERIFY:
        page("2/4 CHECKING M6MCAL.BIN");
        bar(420u);
        break;
    case S_RAW:
        page("3/4 ALL OF THE CHIP -> M6MNAND.BIN");
        bar(big ? 4096u : 8192u);
        text(dec(text(dec(64u, 118u, g.sec, C_TXT), 118u, " / ", C_DIM), 118u, g.blocks, C_TXT), 118u, " BLOCKS", C_DIM);
        text(16u, 162u, "M6MCAL.BIN IS SAVED & CHECKED", C_OK);
        break;
    case S_RAW_VERIFY:
        page("4/4 CHECKING M6MNAND.BIN");
        bar(big ? 15u : 31u);
        text(16u, 162u, "M6MCAL.BIN IS SAVED & CHECKED", C_OK);
        break;
    case S_ASK_M5:
        page("BOTH FILES SAVED & CHECKED");
        nand_table(84u);
        chip_lines(232u);
        m5_line(276u);
        text(16u, 320u, "THAT'S ALL OF IT FOR A CAMERA THAT CAN'T SAVE", C_TXT);
        text(16u, 342u, "PHOTOS: LEAVE W/ MENU.", C_TXT);
        text(16u, 364u, "IF IT CAN, OK COPIES THE M5'S NOR AS WELL", C_TXT);
        text(16u, 386u, "(M5NOR.BIN, 8 MB) & COMPARES.", C_TXT);
        text(16u, 430u, "MENU: EXIT    OK: COPY NOR", C_WARN);
        break;
    case S_M5_WAIT:
        page("WAITING FOR THE M5 (UP TO 15 S)");
        break;
    case S_M5_DUMP:
        page("M5 IS SENDING ITS NOR ...");
        break;
    case S_COMPARE:
        page("COMPARING NAND & NOR");
        break;
    case S_NOR:
        page("1/2 WRITING M5NOR.BIN");
        bar(512u);
        break;
    case S_NOR_VERIFY:
        page("2/2 CHECKING M5NOR.BIN");
        bar(512u);
        break;
    default:
        page(!g.err ? "DONE" : g.raw_ok ? "NAND SAVED, M5 NOT COPIED" : g.nand_ok ? "ONLY THE CALIBRATION IS SAVED" : "FAILED");
        if (g.nand_ok) nand_table(84u);
        if (g.raw_ok) chip_lines(232u);
        if (g.nor_ok) {
            uint32_t x = text(16u, 276u, "NAND / NOR  CAMFILE ", C_TXT);
            if (!g.cam_len) x = text(x, 276u, "MISSING", C_ERR);
            else if (!g.cam_diff) x = text(x, 276u, "SAME", C_OK);
            else x = text(dec(x, 276u, g.cam_diff, C_WARN), 276u, " B DIFFER", C_WARN);
            x = text(x, 276u, ", ADJUST ", C_TXT);
            if (!g.adj_diff) text(x, 276u, "SAME", C_OK);
            else text(dec(x, 276u, g.adj_diff, C_WARN), 276u, " B DIFFER", C_WARN);
        }
        saved(304u, "M6MCAL.BIN", g.nand_ok, "NOT USABLE", C_ERR);
        saved(326u, "M6MNAND.BIN", g.raw_ok, "NOT USABLE", C_ERR);
        saved(348u, "M5NOR.BIN", g.nor_ok == 2u, "NOT SAVED", C_DIM);
        if (g.err) {
            hex(text(text(16u, 376u, g.err, C_ERR), 376u, "  RC ", C_ERR), 376u, (uint32_t)g.err_rc, 8u, C_ERR);
            if (g.m) m5_line(398u);
        }
        text(16u, 430u, "MENU: EXIT, THEN SWITCH OFF & ON", C_WARN);
        break;
    }
    g.api->present_argb();
}

static void enter(uint32_t state) {
    g.state = state;
    g.sec = 0u;
    g.crc = 0u;
    draw();
}

static int32_t fail(const char *why, int32_t rc) {
    if (g.m) look_m5();
    if (g.fd >= 0) g.api->mdf_close(g.fd);
    g.fd = -1;
    if (g.linked) call(g.m->link_put, 0u, 0u, 0u, 0u);
    g.linked = 0u;
    g.err = why;
    g.err_rc = rc;
    enter(S_END);
    return 0;
}

static int32_t nand(uint32_t sec, uint32_t cnt, uint8_t *dst) {
    if (call(g.m->sem_get, SEM_FS, 30000u, 0u, 0u) != 0) return -1;
    dcache_sync();
    int32_t rc = call(g.m->nand_read, g.m->nand_dev, sec, cnt, (uint32_t)(uintptr_t)dst);
    dcache_sync();
    call(g.m->sem_put, SEM_FS, 0u, 0u, 0u);
    return rc;
}

/* unreadable sectors stay 0xFF & are counted */
static uint32_t nand_retry(uint32_t sec, uint32_t cnt, uint8_t *dst) {
    uint32_t bad = 0u;
    if (nand(sec, cnt, dst) == 0 || nand(sec, cnt, dst) == 0) return 0u;
    for (uint32_t i = 0u; i < cnt; i++) {
        uint8_t *p = dst + i * SEC;
        if (nand(sec + i, 1u, p) != 0 && nand(sec + i, 1u, p) != 0) {
            memset(p, 0xFF, SEC);
            bad++;
        }
    }
    return bad;
}

static int32_t sd_write(const void *p, uint32_t len) {
    uint32_t got = 0u;
    dcache_sync();
    int32_t rc = call(g.m->write, (uint32_t)g.fd, (uint32_t)(uintptr_t)p, len, (uint32_t)(uintptr_t)&got);
    return rc != 0 ? rc : got == len ? 0 : -2;
}

static int32_t sd_create(const char *path) {
    g.fd = call(g.m->create, (uint32_t)(uintptr_t)path, 0u, 0u, 0u);
    return g.fd < 0 ? g.fd : 0;
}

static int32_t sd_close(void) {
    int32_t rc = g.api->mdf_close(g.fd);
    g.fd = -1;
    return rc < 0 ? rc : 0;
}

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static int32_t step_nand(void) {
    uint32_t cnt = NAND_SEC - g.sec;
    const struct region *r = 0;
    uint32_t i = 0u;
    for (; i < 8u; i++) {
        if (g.sec < regions[i].sec) { cnt = regions[i].sec - g.sec; break; }
        if (g.sec < regions[i].sec + regions[i].cnt) { r = &regions[i]; cnt = r->sec + r->cnt - g.sec; break; }
    }
    if (cnt > CHUNK) cnt = CHUNK;

    memset(buf, 0xFF, cnt * SEC);
    if (r) {
        if (g.sec == r->sec) {
            tr.r[i].bank = r->bank;
            tr.r[i].copy = r->copy;
            tr.r[i].sec = r->sec;
            tr.r[i].cnt = r->cnt;
        }
        tr.r[i].bad += nand_retry(g.sec, cnt, buf);
        tr.r[i].crc = crc32(tr.r[i].crc, buf, cnt * SEC);
        if (r->bank == 2u && g.sec == r->sec && !g.cam_len && be32(buf + 4) == 0x46434D62u) { /* "FCMb" */
            uint32_t len = be32(buf);
            if (len >= 0x1000u && len <= 0x2FFFFCu) g.cam_len = len;
        }
    }
    g.crc = crc32(g.crc, buf, cnt * SEC);
    int32_t rc = sd_write(buf, cnt * SEC);
    if (rc != 0) return fail("CARD WRITE", rc);
    g.sec += cnt;

    if (g.sec < NAND_SEC) {
        if ((g.sec & 0x3FFu) == 0u) draw();
        return 0;
    }
    tr.magic = 0x44324E56u; /* "D2NV" */
    tr.ver = 1u;
    tr.model = g.m->id;
    tr.data_len = NAND_SEC * SEC;
    tr.data_crc = g.crc;
    tr.n = 8u;
    rc = sd_write(&tr, sizeof tr);
    if (rc == 0) rc = sd_close();
    if (rc != 0) return fail("CARD WRITE", rc);
    g.file_crc = crc32(g.crc, (const uint8_t *)&tr, sizeof tr);
    enter(S_NAND_VERIFY);
    return 0;
}

static uint32_t be16(const uint8_t *p) {
    return ((uint32_t)p[0] << 8) | p[1];
}

/* block 0: header of the image & a list of the 64 blocks that start */
static void find_m6m(void) {
    if (be32(buf) != 0x46554A49u || be32(buf + 4) != 0x54535521u) return; /* FUJITSU! */
    for (uint32_t i = 0u; i < 64u; i++) g.list[i] = (uint16_t)be16(buf + 0x200 + 2u * i);
    for (g.copy = 1u; g.copy < COPIES && g.list[0] > g.copy * COPY_LEN; g.copy++) {}
}

/* stock's own test, on page 0 & 1 */
static uint32_t marked(const uint8_t *spare) {
    uint32_t n = 0u;
    for (uint32_t v = spare[5]; v; v >>= 1) n += v & 1u;
    return spare[0] != 0xFFu || spare[1] != 0xFFu || n < 7u;
}

static uint32_t blank(const uint8_t *p, uint32_t n) {
    while (n--) if (*p++ != 0xFFu) return 0u;
    return 1u;
}

/* a page & its spare. stock's driver keeps all of it if 1 sector is bad, so then it's 1 by 1 & only that one stays 0xFF */
static int32_t nand_page(uint32_t block, uint32_t p, uint8_t *at) {
    page_t read = (page_t)(uintptr_t)g.m->nand_page;
    if (read(block, p, 1u, at, at + DATA) == 0) return 0;
    memset(at, 0xFF, DATA);
    memset(at + DATA, 0, PAGE - DATA); /* stays if the chip doesn't answer */
    if (read(block, p, 1u, at, at + DATA) == 0) return 0;
    if (blank(at + DATA, PAGE - DATA)) return 0; /* no ECC in there, so nothing was written */
    for (uint32_t s = 0u; s < DATA / SEC; s++) {
        uint32_t sec = (block * PAGES + p) * (DATA / SEC) + s, to = (uint32_t)(uintptr_t)at + s * SEC;
        if (call(g.m->nand_raw, sec, 1u, to, 0u) != 0) call(g.m->nand_raw, sec, 1u, to, 0u);
    }
    return -1;
}

/* a block */
static int32_t step_raw(void) {
    uint32_t n = 0u, bad[PAGES];
    if (call(g.m->sem_get, SEM_FS, 30000u, 0u, 0u) != 0) return fail("NAND BUSY", 0);
    dcache_sync();
    for (uint32_t p = 0u; p < PAGES; p++) {
        if (nand_page(g.sec, p, buf + p * PAGE) != 0) bad[n++] = p;
    }
    dcache_sync();
    call(g.m->sem_put, SEM_FS, 0u, 0u, 0u);

    if (marked(buf + DATA) || marked(buf + PAGE + DATA)) g.marked++;
    else for (uint32_t i = 0u; i < n; i++) {
        if (raw.n < BAD_MAX) raw.bad[raw.n] = g.sec * PAGES + bad[i];
        raw.n++;
    }
    if (g.sec == 0u) find_m6m();
    else if (g.copy && g.found < 64u && g.sec == g.list[g.found]) {
        for (uint32_t p = 0u; p < PAGES; p++) g.m6m_crc = crc32(g.m6m_crc, buf + p * PAGE, DATA);
        g.found++;
    }

    g.crc = crc32(g.crc, buf, BLOCK);
    for (uint32_t off = 0u; off < BLOCK; off += CHUNK * SEC) {
        int32_t rc = sd_write(buf + off, BLOCK - off > CHUNK * SEC ? CHUNK * SEC : BLOCK - off);
        if (rc != 0) return fail("CARD WRITE, IS IT FULL?", rc);
    }
    if (++g.sec < g.blocks) {
        if ((g.sec & 15u) == 0u) draw();
        return 0;
    }
    raw.magic = 0x44324E52u; /* "D2NR" */
    raw.ver = 1u;
    raw.model = g.m->id;
    raw.blocks = g.blocks;
    raw.page = PAGE;
    raw.data_crc = g.crc;
    int32_t rc = sd_write(&raw, sizeof raw);
    if (rc == 0) rc = sd_close();
    if (rc != 0) return fail("CARD WRITE, IS IT FULL?", rc);
    g.file_crc = crc32(g.crc, (const uint8_t *)&raw, sizeof raw);
    enter(S_RAW_VERIFY);
    return 0;
}

/* 1 = file read back & matches g.file_crc, 0 = not there yet, <0 = failed */
static int32_t step_verify(const char *path, uint32_t total) {
    uint32_t got = 0u, off = g.sec * SEC, want = total - off;
    if (g.fd < 0) g.fd = g.api->mdf_open(path, 0u, 0u);
    if (g.fd < 0) return fail("CARD READ", g.fd), -1;
    if (want > CHUNK * SEC) want = CHUNK * SEC;
    int32_t rc = g.api->mdf_read(g.fd, buf, want, &got);
    if (rc != 0 || got != want) return fail("CARD READ", rc), -1;
    g.crc = crc32(g.crc, buf, want);
    g.sec += want / SEC;
    if (off + want < total) {
        if ((g.sec & (total > NOR_LEN * 2u ? 0xFFFu : 0x3FFu)) == 0u) draw();
        return 0;
    }
    sd_close();
    if (g.crc != g.file_crc) return fail("CARD DATA DIFFERS", 0), -1;
    return 1;
}

static uint32_t diff_nand_nor(uint32_t sec, uint32_t nor_va, uint32_t len) {
    const uint8_t *nor = (const uint8_t *)(uintptr_t)(NOR_BUF + (nor_va - NOR_VA));
    uint32_t bad = 0u;
    for (uint32_t off = 0u; off < len; off += CHUNK * SEC) {
        uint32_t n = len - off > CHUNK * SEC ? CHUNK * SEC : len - off;
        nand_retry(sec + off / SEC, (n + SEC - 1u) / SEC, buf);
        for (uint32_t i = 0u; i < n; i++) bad += buf[i] != nor[off + i];
    }
    return bad;
}

/* stock takes the CSIO lock (a byte, swapped to 2) & waits for the M5's ready line w/o a limit in both, so look at
 * them first. only look: a lock taken here would never be given back */
static uint32_t link_idle(void) {
    return *(const volatile uint8_t *)(uintptr_t)g.m->csio_lock == 0u && call(g.m->m5_busy, 0u, 0u, 0u, 0u) == 0;
}

static int32_t step_m5_wait(void) {
    if (!g.linked) {
        /* stock's link_get waits for this one w/o a limit */
        if (call(g.m->sem_get, SEM_POWER, 50u, 0u, 0u) != 0) return ++g.sec > 300u ? fail("M5'S BUSY LINE STAYS UP", 0) : 0;
        call(g.m->sem_put, SEM_POWER, 0u, 0u, 0u);
        g.sec = 0u;
        g.linked = 1u;
        g.idle = 0u;
        g.t0 = g.api->get_ms();
        call(g.m->link_get, 0u, 0u, 0u, 0u); /* powers the M5 up if it's off, waits <= 2 s */
    }
    g.idle = link_idle() ? g.idle + 1u : 0u;
    if (g.idle == 5u) {
        enter(S_M5_DUMP);
        return 0;
    }
    if (++g.sec > 300u) return fail("M5 DOES NOT ANSWER", 0);
    g.api->sleep_ms(50u);
    return 0;
}

static int32_t step_m5_dump(void) {
    g.t0 = g.api->get_ms(); /* 10 s = accepted but nothing came, less = refused */
    dcache_sync();
    int32_t rc = call(g.m->nor_dump, 0u, 0u, 0u, 0u);
    dcache_sync();
    if (rc != 0) return fail("M5 DID NOT SEND ITS NOR", rc);
    call(g.m->link_put, 0u, 0u, 0u, 0u);
    g.linked = 0u;
    g.file_crc = crc32(0u, (const uint8_t *)(uintptr_t)NOR_BUF, NOR_LEN);
    enter(S_COMPARE);
    return 0;
}

static int32_t step_compare(void) {
    uint32_t cam = tr.r[4].bad ? 0x2000u : 0x400u, adj = tr.r[2].bad ? 0x300u : 0x200u;
    g.cam_diff = g.cam_len ? diff_nand_nor(cam, NOR_CAM, g.cam_len + 4u) : 0u;
    g.adj_diff = diff_nand_nor(adj, NOR_ADJ, 0x2000u);
    g.nor_ok = 1u;
    int32_t rc = sd_create("I:\\M5NOR.BIN");
    if (rc != 0) return fail("CARD WRITE", rc);
    enter(S_NOR);
    return 0;
}

static int32_t step_nor(void) {
    int32_t rc = sd_write((const void *)(uintptr_t)(NOR_BUF + g.sec * SEC), CHUNK * SEC);
    if (rc != 0) return fail("CARD WRITE", rc);
    g.sec += CHUNK;
    if (g.sec * SEC < NOR_LEN) {
        if ((g.sec & 0x3FFu) == 0u) draw();
        return 0;
    }
    rc = sd_close();
    if (rc != 0) return fail("CARD WRITE", rc);
    enter(S_NOR_VERIFY);
    return 0;
}

static int32_t step_menu(uint32_t next) {
    uint32_t k = keys();
    if (k & DP2M_BTN_MENU) return 1;
    if ((k & DP2M_BTN_OK) && next != S_END) {
        if (next == S_NAND) {
            int32_t rc = sd_create("I:\\M6MCAL.BIN");
            if (rc != 0) return fail("CARD WRITE", rc);
        }
        enter(next);
        return 0;
    }
    g.api->sleep_ms(33u);
    return 0;
}

static int32_t step(void) {
    int32_t rc;
    switch (g.state) {
    case S_START:   return step_menu(S_NAND);
    case S_NAND:    return step_nand();
    case S_NAND_VERIFY:
        rc = step_verify("I:\\M6MCAL.BIN", NAND_SEC * SEC + sizeof tr);
        if (rc > 0) {
            g.nand_ok = 1u;
            rc = sd_create("I:\\M6MNAND.BIN");
            if (rc != 0) return fail("CARD WRITE", rc);
            enter(S_RAW);
        }
        return 0;
    case S_RAW:     return step_raw();
    case S_RAW_VERIFY:
        if (step_verify("I:\\M6MNAND.BIN", g.blocks * BLOCK + sizeof raw) > 0) {
            g.raw_ok = 1u;
            g.prev = 0xFFFFFFFFu;
            look_m5();
            enter(S_ASK_M5);
        }
        return 0;
    case S_ASK_M5:  return step_menu(S_M5_WAIT);
    case S_M5_WAIT: return step_m5_wait();
    case S_M5_DUMP: return step_m5_dump();
    case S_COMPARE: return step_compare();
    case S_NOR:     return step_nor();
    case S_NOR_VERIFY:
        if (step_verify("I:\\M5NOR.BIN", NOR_LEN) > 0) {
            g.nor_ok = 2u;
            g.prev = 0xFFFFFFFFu;
            enter(S_END);
        }
        return 0;
    default:        return step_menu(S_END);
    }
}

int32_t dp2m_rescue_entry(const struct dp2m_app_api *api, uint32_t cmd, uint32_t arg) {
    (void)arg;
    if (cmd == DP2M_APP_INIT) {
        g.api = api;
        g.fd = -1;
        g.prev = 0xFFFFFFFFu;
        for (uint32_t i = 0u; i < 256u; i++) {
            uint32_t c = i;
            for (uint32_t k = 0u; k < 8u; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
            crc_tab[i] = c;
        }
        g.m = find_model();
        if (!g.m) return fail("UNKNOWN FIRMWARE, NOTHING READ", 0);
        /* sectors a page, pages a block, blocks */
        g.blocks = *(const volatile uint32_t *)(uintptr_t)(g.m->chip + 12u);
        if (*(const volatile uint16_t *)(uintptr_t)(g.m->chip + 4u) != 0x0440u || (g.blocks != 1024u && g.blocks != 2048u))
            return fail("UNKNOWN NAND, NOTHING READ", (int32_t)g.blocks);
        enter(S_START);
        return 0;
    }
    if (cmd == DP2M_APP_STEP) return step();
    if (cmd == DP2M_APP_SHUTDOWN) {
        if (g.fd >= 0) g.api->mdf_close(g.fd);
        g.fd = -1;
        if (g.linked) call(g.m->link_put, 0u, 0u, 0u, 0u);
        g.linked = 0u;
        return 0;
    }
    return -1;
}
