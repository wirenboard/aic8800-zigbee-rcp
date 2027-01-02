/* C models of the kernels in zbsoftk.S (host build), bit for bit */
static inline uint32_t fs_shsub16(uint32_t a, uint32_t b)
{
    return (uint32_t)(((int16_t)(a >> 16) - (int16_t)(b >> 16)) >> 1) << 16 | (((uint32_t)((int16_t)a - (int16_t)b) >> 1) & 0xFFFF);
}
static inline uint32_t fs_m5(const uint32_t *p, uint32_t s)
{
    return fs_qadd16(fs_qadd16(fs_qadd16(p[0], p[s]), fs_qadd16(p[2 * s], p[3 * s])), p[4 * s]);
}
#define FS_PK(hi, lo) (((uint32_t)(hi) & 0xFFFF0000u) | (uint32_t)(lo) >> 16)

/* ng groups of 4 chips from p on (sums of 5 samples, then [1 2 2 1] / 4 over the pulse of every chip), turned back by the phase
 * ph + dw x pair (2^32 = one turn). Per group 4 words (odd chip in the high half, even chip in the low one):
 *   c[0], c[2]  the chips 0, 1 and 2, 3: Re of the even, Im of the odd one
 *   c[1]        the chips 0, 1: Im of the even, Re of the odd one
 *   c[3]        the chip 2: as c[2], of (late - early) / 2, in the high half; the low one is noise */
static uint32_t fs_kfront(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng, uint32_t s)
{
#define FS_M5(n) (s ? fs_m5(p + 5 * (n) * s, s) : p[n])      /* s = 0: p holds the sums of 5 */
    ph = (ph & ~15u) | ((8 - ng) * 2 & 15), dw = (dw & ~15u) | 1;
    uint32_t b0 = FS_M5(0), b1 = FS_M5(1);
    do {
        for (uint32_t i = 0; i < 2; i++, p += s ? 20 * s : 4) {
            const uint32_t b2 = FS_M5(2), b3 = FS_M5(3), b4 = FS_M5(4), b5 = FS_M5(5);
            const uint32_t a = fs_shadd16(fs_qadd16(b1, b2), fs_shadd16(b0, b3)), b = fs_shadd16(fs_qadd16(b3, b4), fs_shadd16(b2, b5));
            const uint32_t r = fs_nco[ph >> 25];
            ph += dw;
            *c++ = FS_PK(fs_smusdx(b, r), fs_smuad(a, r));
            *c++ = i ? (uint32_t)fs_smuad(fs_shsub16(b3, b0), r) : FS_PK(fs_smuad(b, r), fs_smusdx(a, r));
            b0 = b4, b1 = b5;
        }
    } while (ph & 15);
    return ph;
}
#define fs_kfront1(c, p, ph, dw, ng) fs_kfront(c, p, ph, dw, ng, 1)
#define fs_kfronts(c, p, ph, dw, ng) fs_kfront(c, p, ph, dw, ng, 0)
#define fs_kfront2(c, p, ph, dw, ng) fs_kfront(c, p, ph, dw, ng, 2)

/* the largest of the 16 correlations (low word) and its symbol (high word) */
static uint64_t fs_kcorr(const uint32_t *c)
{
    static const uint8_t ord[8] = {0, 4, 1, 5, 2, 6, 3, 7};
    int32_t m[2] = {0, 0};
    uint32_t b[2] = {0, 8};
    for (uint32_t n = 0; n < 8; n++) {
        const uint32_t k = ord[n];
        int32_t e = 0, o = 0;
        for (uint32_t g = 0; g < 8; g++) {
            const uint32_t *t = fs_sgn + 2 * ((g - k) & 7), *x = c + 4 * g;
            e += (int16_t)t[0] * (int16_t)x[0] + (int16_t)t[1] * (int16_t)x[2];
            o += (int16_t)(t[1] >> 16) * (int16_t)(x[2] >> 16) - (int16_t)(t[0] >> 16) * (int16_t)(x[0] >> 16);
        }
        if (!n || o + e > m[0])
            m[0] = o + e, b[0] = k;
        if (!n || e - o > m[1])
            m[1] = e - o, b[1] = k + 8;
    }
    return m[0] >= m[1] ? (uint64_t)b[0] << 32 | (uint32_t)m[0] : (uint64_t)b[1] << 32 | (uint32_t)m[1];
}

/* for the symbol k: the sum of the phase words (low word), of the timing words (high word) */
static uint64_t fs_ktrack(const uint32_t *c, uint32_t k)
{
    const uint32_t *t = fs_sgn + (k & 8 ? 30 : 0) + 2 * (-k & 7);
    int32_t p = 0, q = 0;
    for (uint32_t g = 0; g < 8; g++, t += 2, c += 4)
        p += fs_smuad(t[0], c[1]), q += (int16_t)t[1] * (int16_t)(c[3] >> 16);
    return (uint64_t)(uint32_t)q << 32 | (uint32_t)p;
}
#ifdef FS_EXPORT                                    /* for the test that runs the assembly against these models */
uint32_t m_kfront(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng, uint32_t s) { return fs_kfront(c, p, ph, dw, ng, s); }
uint64_t m_kcorr(const uint32_t *c) { return fs_kcorr(c); }
uint64_t m_ktrack(const uint32_t *c, uint32_t k) { return fs_ktrack(c, k); }
#endif
