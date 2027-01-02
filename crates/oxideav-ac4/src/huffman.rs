//! ASF Huffman codebooks from ETSI TS 103 190-1 Annex A.
//!
//! The codebook `_LEN[]` and `_CW[]` arrays are transcribed verbatim
//! from the normative accompaniment file `ts_10319001v010401p0.zip`
//! (`ts_103190_tables.c`) that ETSI publishes alongside the spec — per
//! Annex A.0 of the spec, the tables "are available in the accompanying
//! file". They are normative numeric constants (uncopyrightable facts).
//!
//! Each codebook `n` has entries `i = 0 .. codebook_length-1`. The
//! encoder maps a source symbol to `i`; the decoder reads
//! `ASF_HCB_n_LEN[i]` bits from the stream as MSB-first codeword and
//! compares against `ASF_HCB_n_CW[i]`. The first match wins.
//!
//! The 11 spectral codebooks (ASF_HCB_1..ASF_HCB_11) have
//! codebook-specific dimension / modulus / offset metadata used to
//! split a decoded symbol back into per-line quantised values (§5.1.2,
//! Pseudocode 19). See [`Hcb`].
//!
//! The decoder here is the simple "read one bit, try one codebook entry"
//! reference implementation. Sufficient for correctness; not optimised.

use oxideav_core::bits::BitReader;
use oxideav_core::{Error, Result};

/// Metadata for one spectral Huffman codebook — dimensions, moduli,
/// offset and sign-flag per Tables A.2..A.15.
pub struct Hcb {
    pub len: &'static [u8],
    pub cw: &'static [u32],
    pub dim: u8,
    pub cb_mod: u32,
    pub cb_mod2: u32,
    pub cb_mod3: u32,
    pub cb_off: i32,
    pub unsigned: bool,
}

/// Binary decode tree of one `(lens, cws)` codebook: `nodes[n][bit]`
/// is `0` for "no codeword continues here", a positive node index, or
/// `−(index + 1)` for the codeword `index` ending on that bit.
const FAST_LUT_BITS: u32 = 9;
const FAST_LUT_SIZE: usize = 1 << FAST_LUT_BITS;

thread_local! {
    static FAST_BIT_BINDING: std::cell::Cell<Option<(usize, *const u8, usize)>> =
        const { std::cell::Cell::new(None) };
}

pub(crate) struct FastBitScope<'a> {
    prev: Option<(usize, *const u8, usize)>,
    _marker: core::marker::PhantomData<&'a [u8]>,
}

impl<'a> FastBitScope<'a> {
    #[inline]
    pub(crate) fn new(br_id: usize, data: &'a [u8]) -> Self {
        let cur = Some((br_id, data.as_ptr(), data.len()));
        let prev = FAST_BIT_BINDING.with(|cell| cell.replace(cur));
        Self {
            prev,
            _marker: core::marker::PhantomData,
        }
    }
}

impl Drop for FastBitScope<'_> {
    #[inline]
    fn drop(&mut self) {
        let prev = self.prev;
        FAST_BIT_BINDING.with(|cell| cell.set(prev));
    }
}

pub(crate) struct FastBitReader<'a> {
    data: &'a [u8],
    bit_pos: usize,
    buf: u64,
    avail: u32,
}

impl<'a> FastBitReader<'a> {
    #[inline]
    pub(crate) fn new(data: &'a [u8], start_bit: usize) -> Self {
        let mut r = Self {
            data,
            bit_pos: start_bit,
            buf: 0,
            avail: 0,
        };
        r.refill();
        r
    }

    #[inline(always)]
    pub(crate) fn bit_pos(&self) -> usize {
        self.bit_pos
    }

    #[inline(always)]
    pub(crate) fn refill(&mut self) {
        let byte_idx = self.bit_pos >> 3;
        let bit_off = (self.bit_pos & 7) as u32;
        let len = self.data.len();
        if byte_idx + 8 <= len {
            let word = u64::from_be_bytes(
                self.data[byte_idx..byte_idx + 8]
                    .try_into()
                    .unwrap(),
            );
            self.buf = word << bit_off;
            self.avail = 64 - bit_off;
        } else if byte_idx < len {
            let rem = len - byte_idx;
            let mut word = 0u64;
            for i in 0..rem {
                word |= u64::from(self.data[byte_idx + i]) << (56 - i * 8);
            }
            self.buf = word << bit_off;
            self.avail = (rem * 8).saturating_sub(bit_off as usize) as u32;
        } else {
            self.buf = 0;
            self.avail = 0;
        }
    }

    #[inline(always)]
    pub(crate) fn ensure(&mut self, bits: u32) {
        if self.avail < bits {
            self.refill();
        }
    }

    #[inline(always)]
    pub(crate) fn consume(&mut self, bits: u32) {
        self.buf = self.buf.wrapping_shl(bits);
        self.avail -= bits;
        self.bit_pos += bits as usize;
    }

    #[inline(always)]
    pub(crate) fn read_bit(&mut self) -> Result<bool> {
        if self.avail == 0 {
            self.refill();
            if self.avail == 0 {
                return Err(Error::invalid("ac4: unexpected end of bitstream"));
            }
        }
        let b = (self.buf >> 63) != 0;
        self.buf <<= 1;
        self.avail -= 1;
        self.bit_pos += 1;
        Ok(b)
    }

    #[inline(always)]
    pub(crate) fn read_u32(&mut self, bits: u32) -> Result<u32> {
        if bits == 0 {
            return Ok(0);
        }
        if self.avail < bits {
            self.refill();
            if self.avail < bits {
                return Err(Error::invalid("ac4: unexpected end of bitstream"));
            }
        }
        let v = (self.buf >> (64 - bits)) as u32;
        self.buf = self.buf.wrapping_shl(bits);
        self.avail -= bits;
        self.bit_pos += bits as usize;
        Ok(v)
    }
}

#[inline]
pub(crate) fn with_fast_reader<R>(
    br: &mut BitReader<'_>,
    f: impl FnOnce(&mut FastBitReader<'_>) -> Result<R>,
) -> Option<Result<R>> {
    let br_id = br as *const BitReader<'_> as usize;
    let (id, ptr, len) = FAST_BIT_BINDING.with(|cell| cell.get())?;
    if id != br_id {
        return None;
    }
    let start_bit = br.bit_position() as usize;
    if start_bit > len.saturating_mul(8) {
        return None;
    }
    #[allow(unsafe_code)]
    let slice = unsafe { core::slice::from_raw_parts(ptr, len) };
    let mut fbr = FastBitReader::new(slice, start_bit);
    let res = f(&mut fbr);
    if res.is_ok() {
        let consumed = fbr.bit_pos().saturating_sub(start_bit);
        if consumed > 0 {
            if let Err(e) = br.skip(consumed as u32) {
                return Some(Err(e));
            }
        }
    }
    Some(res)
}

#[derive(Clone, Copy)]
struct SkipNode {
    bits: u8,
    offset: u32,
}

pub(crate) struct HuffTree {
    lut: Box<[u16; FAST_LUT_SIZE]>,
    bin_nodes: Vec<[i16; 2]>,
    nodes: Vec<SkipNode>,
    table: Vec<i16>,
}

impl HuffTree {
    pub(crate) fn build(lens: &[u8], cws: &[u32]) -> Self {
        const MAX_SKIP: u8 = 10;
        let mut bin_nodes: Vec<[i16; 2]> = vec![[0, 0]];
        for (i, (&l, &cw)) in lens.iter().zip(cws).enumerate() {
            if l == 0 || l > 32 {
                continue;
            }
            let mut n = 0usize;
            for depth in (0..l).rev() {
                let bit = ((cw >> depth) & 1) as usize;
                let slot = bin_nodes[n][bit];
                if depth == 0 {
                    if slot >= 0 {
                        bin_nodes[n][bit] = -(i as i16 + 1);
                    }
                } else if slot < 0 {
                    break;
                } else if slot == 0 {
                    bin_nodes.push([0, 0]);
                    let next = bin_nodes.len() - 1;
                    bin_nodes[n][bit] = next as i16;
                    n = next;
                } else {
                    n = slot as usize;
                }
            }
        }
        let mut lut = Box::new([0u16; FAST_LUT_SIZE]);
        for idx in 0..FAST_LUT_SIZE {
            let mut n = 0usize;
            let mut entry = 0u16;
            let mut done = false;
            for shift in (0..FAST_LUT_BITS).rev() {
                let b = (idx >> shift) & 1;
                let slot = bin_nodes[n][b];
                if slot < 0 {
                    let sym = (-slot - 1) as u32;
                    let clen = FAST_LUT_BITS - shift;
                    entry = if sym < 2048 {
                        ((clen as u16) << 11) | (sym as u16)
                    } else {
                        0xFFFF
                    };
                    done = true;
                    break;
                }
                if slot == 0 {
                    entry = 0;
                    done = true;
                    break;
                }
                n = slot as usize;
            }
            if !done {
                entry = if n < 0x7FFF {
                    0x8000 | (n as u16)
                } else {
                    0xFFFF
                };
            }
            lut[idx] = entry;
        }
        let mut min_d = vec![1u8; bin_nodes.len()];
        for n in (0..bin_nodes.len()).rev() {
            let s0 = bin_nodes[n][0];
            let s1 = bin_nodes[n][1];
            let d0 = if s0 <= 0 {
                1
            } else {
                min_d[s0 as usize].saturating_add(1)
            };
            let d1 = if s1 <= 0 {
                1
            } else {
                min_d[s1 as usize].saturating_add(1)
            };
            min_d[n] = d0.min(d1);
        }
        let mut nodes = vec![SkipNode { bits: 0, offset: 0 }];
        let mut table: Vec<i16> = Vec::new();
        let mut memo = vec![0i16; bin_nodes.len()];
        fn convert(
            bin_idx: usize,
            bin_nodes: &[[i16; 2]],
            min_d: &[u8],
            nodes: &mut Vec<SkipNode>,
            table: &mut Vec<i16>,
            memo: &mut [i16],
        ) -> i16 {
            if memo[bin_idx] != 0 {
                return memo[bin_idx];
            }
            let k = min_d[bin_idx].min(MAX_SKIP);
            let my_idx = nodes.len() as i16;
            memo[bin_idx] = my_idx;
            let off = table.len();
            nodes.push(SkipNode {
                bits: k,
                offset: off as u32,
            });
            let span = 1usize << k;
            table.resize(off + span, 0);
            for bits_val in 0..span {
                let mut cur = bin_idx;
                let mut res = 0i16;
                let mut terminated = false;
                for shift in (0..k).rev() {
                    let b = (bits_val >> shift) & 1;
                    let slot = bin_nodes[cur][b];
                    if slot <= 0 {
                        res = slot;
                        terminated = true;
                        break;
                    }
                    cur = slot as usize;
                }
                if !terminated {
                    res = convert(cur, bin_nodes, min_d, nodes, table, memo);
                }
                table[off + bits_val] = res;
            }
            my_idx
        }
        let _ = convert(0, &bin_nodes, &min_d, &mut nodes, &mut table, &mut memo);
        Self {
            lut,
            bin_nodes,
            nodes,
            table,
        }
    }

    #[inline(always)]
    pub(crate) fn decode_fast(&self, fbr: &mut FastBitReader<'_>) -> Result<u32> {
        if fbr.avail < 24 {
            fbr.refill();
        }
        let idx = (fbr.buf >> (64 - FAST_LUT_BITS)) as usize;
        let entry = self.lut[idx];
        if (entry & 0x8000) == 0 {
            if entry == 0 {
                return Err(Error::invalid("ac4: no matching Huffman codeword"));
            }
            let clen = u32::from(entry >> 11);
            if clen > fbr.avail {
                return Err(Error::invalid("ac4: unexpected end of bitstream"));
            }
            fbr.consume(clen);
            return Ok(u32::from(entry & 0x7FF));
        }
        self.decode_fast_slow(fbr, entry)
    }

    #[cold]
    fn decode_fast_slow(&self, fbr: &mut FastBitReader<'_>, entry: u16) -> Result<u32> {
        let mut n = if entry == 0xFFFF {
            0usize
        } else {
            if fbr.avail < FAST_LUT_BITS {
                return Err(Error::invalid("ac4: unexpected end of bitstream"));
            }
            fbr.consume(FAST_LUT_BITS);
            (entry & 0x7FFF) as usize
        };
        let bin_nodes = self.bin_nodes.as_slice();
        loop {
            let b = usize::from(fbr.read_bit()?);
            let slot = bin_nodes[n][b];
            if slot < 0 {
                return Ok((-slot - 1) as u32);
            }
            if slot == 0 {
                return Err(Error::invalid("ac4: no matching Huffman codeword"));
            }
            n = slot as usize;
        }
    }

    #[inline(always)]
    pub(crate) fn decode(&self, br: &mut BitReader<'_>) -> Result<u32> {
        let nodes = self.nodes.as_slice();
        let table = self.table.as_slice();
        let mut n = 1usize;
        loop {
            let node = nodes[n];
            let chunk = if node.bits == 1 {
                usize::from(br.read_bit()?)
            } else {
                br.read_u32(u32::from(node.bits))? as usize
            };
            let slot = table[node.offset as usize + chunk];
            if slot < 0 {
                return Ok((-slot - 1) as u32);
            }
            if slot == 0 {
                return Err(Error::invalid("ac4: no matching Huffman codeword"));
            }
            n = slot as usize;
        }
    }
}

struct HuffCache {
    last_key: HuffKey,
    last_idx: usize,
    entries: Vec<(HuffKey, HuffTree)>,
}

impl HuffCache {
    const fn new() -> Self {
        Self {
            last_key: (0, 0, 0),
            last_idx: 0,
            entries: Vec::new(),
        }
    }
}

thread_local! {
    static TREES: std::cell::RefCell<HuffCache> =
        const { std::cell::RefCell::new(HuffCache::new()) };
}

type HuffKey = (usize, usize, usize);

pub fn huff_decode(
    br: &mut BitReader<'_>,
    lens: &'static [u8],
    cws: &'static [u32],
) -> Result<u32> {
    debug_assert_eq!(lens.len(), cws.len());
    let key: HuffKey = (cws.as_ptr() as usize, lens.as_ptr() as usize, cws.len());
    TREES.with(|cell| {
        let mut cache = cell.borrow_mut();
        let idx = if cache.last_key == key && cache.last_idx < cache.entries.len() {
            cache.last_idx
        } else if let Some(pos) = cache.entries.iter().position(|(k, _)| *k == key) {
            cache.last_key = key;
            cache.last_idx = pos;
            pos
        } else {
            let pos = cache.entries.len();
            cache.entries.push((key, HuffTree::build(lens, cws)));
            cache.last_key = key;
            cache.last_idx = pos;
            pos
        };
        cache.entries[idx].1.decode(br)
    })
}

/// Table-scan form of [`huff_decode`] — the reference the tree walk is
/// tested against.
#[doc(hidden)]
pub fn huff_decode_scan(br: &mut BitReader<'_>, lens: &[u8], cws: &[u32]) -> Result<u32> {
    let mut code: u32 = 0;
    let mut width: u8 = 0;
    while width < 32 {
        let b = br.read_u32(1)?;
        code = (code << 1) | b;
        width += 1;
        for (i, &l) in lens.iter().enumerate() {
            if l == width && cws[i] == code {
                return Ok(i as u32);
            }
        }
    }
    Err(Error::invalid("ac4: no matching Huffman codeword"))
}

include!("huffman_tables.rs");

/// ASF spectral codebooks (1..=11). Index 0 is a sentinel "all-zero"
/// band and carries no bitstream data.
pub fn asf_hcb(cb_idx: u32) -> Option<&'static Hcb> {
    match cb_idx {
        1 => Some(&HCB1),
        2 => Some(&HCB2),
        3 => Some(&HCB3),
        4 => Some(&HCB4),
        5 => Some(&HCB5),
        6 => Some(&HCB6),
        7 => Some(&HCB7),
        8 => Some(&HCB8),
        9 => Some(&HCB9),
        10 => Some(&HCB10),
        11 => Some(&HCB11),
        _ => None,
    }
}

#[derive(Clone, Copy)]
pub(crate) struct QspecEntry {
    pub(crate) q: [i8; 4],
    pub(crate) nz: u8,
}

pub(crate) struct AsfHcbFast {
    pub(crate) tree: HuffTree,
    pub(crate) qspec_lut: Vec<QspecEntry>,
}

impl AsfHcbFast {
    fn build(hcb: &Hcb) -> Self {
        let tree = HuffTree::build(hcb.len, hcb.cw);
        let mut qspec_lut = Vec::with_capacity(hcb.len.len());
        for idx in 0..hcb.len.len() as u32 {
            let mut tmp = [0i32; 4];
            split_qspec(hcb, idx, &mut tmp);
            let nz = u8::from(tmp[0] != 0)
                + u8::from(tmp[1] != 0)
                + u8::from(tmp[2] != 0)
                + u8::from(tmp[3] != 0);
            qspec_lut.push(QspecEntry {
                q: [tmp[0] as i8, tmp[1] as i8, tmp[2] as i8, tmp[3] as i8],
                nz,
            });
        }
        Self { tree, qspec_lut }
    }
}

pub(crate) fn asf_fast_hcb(cb_idx: u32) -> Option<&'static AsfHcbFast> {
    static TABLES: std::sync::OnceLock<[AsfHcbFast; 11]> = std::sync::OnceLock::new();
    let idx = cb_idx.checked_sub(1)? as usize;
    if idx >= 11 {
        return None;
    }
    let arr = TABLES.get_or_init(|| {
        [
            AsfHcbFast::build(&HCB1),
            AsfHcbFast::build(&HCB2),
            AsfHcbFast::build(&HCB3),
            AsfHcbFast::build(&HCB4),
            AsfHcbFast::build(&HCB5),
            AsfHcbFast::build(&HCB6),
            AsfHcbFast::build(&HCB7),
            AsfHcbFast::build(&HCB8),
            AsfHcbFast::build(&HCB9),
            AsfHcbFast::build(&HCB10),
            AsfHcbFast::build(&HCB11),
        ]
    });
    Some(&arr[idx])
}

pub(crate) fn scalefac_tree() -> &'static HuffTree {
    static TREE: std::sync::OnceLock<HuffTree> = std::sync::OnceLock::new();
    TREE.get_or_init(|| HuffTree::build(HCB_SCALEFAC_LEN, HCB_SCALEFAC_CW))
}

pub(crate) fn snf_tree() -> &'static HuffTree {
    static TREE: std::sync::OnceLock<HuffTree> = std::sync::OnceLock::new();
    TREE.get_or_init(|| HuffTree::build(HCB_SNF_LEN, HCB_SNF_CW))
}

/// Split one decoded spectral-codebook symbol into its N quantised
/// lines per Pseudocode 19 in §5.1.2.2. Writes 2 or 4 outputs depending
/// on `dim`.
#[inline]
pub fn split_qspec(hcb: &Hcb, mut cb_idx: u32, out: &mut [i32]) {
    if hcb.dim == 4 {
        debug_assert!(out.len() >= 4);
        if hcb.cb_mod == 3 && hcb.cb_mod2 == 9 && hcb.cb_mod3 == 27 {
            let off = hcb.cb_off;
            let q1 = cb_idx / 27;
            let r1 = cb_idx - q1 * 27;
            let q2 = r1 / 9;
            let r2 = r1 - q2 * 9;
            let q3 = r2 / 3;
            let q4 = r2 - q3 * 3;
            out[0] = q1 as i32 - off;
            out[1] = q2 as i32 - off;
            out[2] = q3 as i32 - off;
            out[3] = q4 as i32 - off;
            return;
        }
        let q1 = (cb_idx / hcb.cb_mod3) as i32 - hcb.cb_off;
        cb_idx -= (q1 + hcb.cb_off) as u32 * hcb.cb_mod3;
        let q2 = (cb_idx / hcb.cb_mod2) as i32 - hcb.cb_off;
        cb_idx -= (q2 + hcb.cb_off) as u32 * hcb.cb_mod2;
        let q3 = (cb_idx / hcb.cb_mod) as i32 - hcb.cb_off;
        cb_idx -= (q3 + hcb.cb_off) as u32 * hcb.cb_mod;
        let q4 = cb_idx as i32 - hcb.cb_off;
        out[0] = q1;
        out[1] = q2;
        out[2] = q3;
        out[3] = q4;
    } else {
        debug_assert!(out.len() >= 2);
        let off = hcb.cb_off;
        let (q1, q2) = match hcb.cb_mod {
            8 => (cb_idx >> 3, cb_idx & 7),
            9 => {
                let q = cb_idx / 9;
                (q, cb_idx - q * 9)
            }
            13 => {
                let q = cb_idx / 13;
                (q, cb_idx - q * 13)
            }
            17 => {
                let q = cb_idx / 17;
                (q, cb_idx - q * 17)
            }
            m => {
                let q = cb_idx / m;
                (q, cb_idx - q * m)
            }
        };
        out[0] = q1 as i32 - off;
        out[1] = q2 as i32 - off;
    }
}

/// Extension-code decoder for codebook 11, Pseudocode 20 in §5.1.2.2:
/// unary prefix giving N_ext, then (N_ext + 4) magnitude bits ->
/// 2^(N_ext+4) + ext_val.
pub fn ext_decode(br: &mut BitReader<'_>) -> Result<u32> {
    let mut n_ext: u32 = 0;
    while br.read_bit()? {
        n_ext += 1;
    }
    // The escape prefix is a unary run; a hostile stream can run it
    // past the 32-bit reader (and past any representable spectral
    // value). Bound it so `bits` stays a valid read width and the
    // `(1 << bits) + ext_val` sum cannot overflow.
    if n_ext > 20 {
        return Err(Error::invalid("ac4: ext_decode escape run too long"));
    }
    let bits = n_ext + 4;
    let ext_val = br.read_u32(bits)?;
    Ok((1u32 << bits) + ext_val)
}

#[inline]
pub(crate) fn ext_decode_fast(fbr: &mut FastBitReader<'_>) -> Result<u32> {
    fbr.ensure(32);
    let ones = (!fbr.buf).leading_zeros();
    if ones < fbr.avail && ones <= 20 {
        fbr.consume(ones + 1);
        let bits = ones + 4;
        let ext_val = fbr.read_u32(bits)?;
        return Ok((1u32 << bits) + ext_val);
    }
    let mut n_ext: u32 = 0;
    while fbr.read_bit()? {
        n_ext += 1;
        if n_ext > 20 {
            return Err(Error::invalid("ac4: ext_decode escape run too long"));
        }
    }
    let bits = n_ext + 4;
    let ext_val = fbr.read_u32(bits)?;
    Ok((1u32 << bits) + ext_val)
}

#[cfg(test)]
mod tests {
    use super::*;
    use oxideav_core::bits::BitWriter;

    #[test]
    fn scalefac_roundtrip_index_60() {
        // The DC element of ASF_HCB_SCALEFAC is at index 60 with a
        // 1-bit codeword "0" (len=1, cw=0x1). Writing one '1' bit
        // should decode to 60.
        let mut bw = BitWriter::new();
        bw.write_u32(HCB_SCALEFAC_CW[60], HCB_SCALEFAC_LEN[60] as u32);
        bw.align_to_byte();
        let bytes = bw.finish();
        let mut br = BitReader::new(&bytes);
        let idx = huff_decode(&mut br, HCB_SCALEFAC_LEN, HCB_SCALEFAC_CW).unwrap();
        assert_eq!(idx, 60);
    }

    #[test]
    fn snf_short_codeword() {
        // ASF_HCB_SNF index 13 has len=3, cw=0x4. Decode should
        // return 13.
        let mut bw = BitWriter::new();
        bw.write_u32(HCB_SNF_CW[13], HCB_SNF_LEN[13] as u32);
        bw.align_to_byte();
        let bytes = bw.finish();
        let mut br = BitReader::new(&bytes);
        let idx = huff_decode(&mut br, HCB_SNF_LEN, HCB_SNF_CW).unwrap();
        assert_eq!(idx, 13);
    }

    #[test]
    fn hcb1_known_entry() {
        // HCB1 index 40 has the shortest codeword (len=1, cw=1).
        let mut bw = BitWriter::new();
        bw.write_u32(HCB1.cw[40], HCB1.len[40] as u32);
        bw.align_to_byte();
        let bytes = bw.finish();
        let mut br = BitReader::new(&bytes);
        let idx = huff_decode(&mut br, HCB1.len, HCB1.cw).unwrap();
        assert_eq!(idx, 40);
    }

    #[test]
    fn split_qspec_dim2_unsigned() {
        // HCB5 is dim=2, cb_mod=9, cb_off=4. An index of 40 (center)
        // should map to (0, 0).
        let mut out = [0i32; 4];
        split_qspec(&HCB5, 40, &mut out);
        assert_eq!(out[0], 0);
        assert_eq!(out[1], 0);
    }

    #[test]
    fn split_qspec_dim4_signed() {
        // HCB1 has dim=4, cb_mod=3, cb_off=1; index 40 is the centre
        // (0,0,0,0).
        let mut out = [0i32; 4];
        split_qspec(&HCB1, 40, &mut out);
        assert_eq!(out, [0, 0, 0, 0]);
    }

    #[test]
    fn ext_decode_n0_v0() {
        // n_ext = 0 -> unary "0" (one zero bit), then 4 value bits = 0.
        // Output should be 2^4 + 0 = 16.
        let mut bw = BitWriter::new();
        bw.write_u32(0, 1); // unary terminator
        bw.write_u32(0, 4); // 4 value bits
        bw.align_to_byte();
        let bytes = bw.finish();
        let mut br = BitReader::new(&bytes);
        assert_eq!(ext_decode(&mut br).unwrap(), 16);
    }

    #[test]
    fn ext_decode_n1_v5() {
        // n_ext=1: unary "1,0", then 5 value bits = 5.
        // Output should be 2^5 + 5 = 37.
        let mut bw = BitWriter::new();
        bw.write_u32(1, 1);
        bw.write_u32(0, 1);
        bw.write_u32(5, 5);
        bw.align_to_byte();
        let bytes = bw.finish();
        let mut br = BitReader::new(&bytes);
        assert_eq!(ext_decode(&mut br).unwrap(), 37);
    }

    /// All 13 ASF Huffman codebooks (SCALEFAC, SNF, HCB1..HCB11) paired up
    /// for a single sweep test rather than 13 individual tests.
    fn all_asf_tables() -> Vec<(&'static str, &'static [u8], &'static [u32])> {
        vec![
            ("ASF_HCB_SCALEFAC", HCB_SCALEFAC_LEN, HCB_SCALEFAC_CW),
            ("ASF_HCB_SNF", HCB_SNF_LEN, HCB_SNF_CW),
            ("ASF_HCB_1", HCB1_LEN, HCB1_CW),
            ("ASF_HCB_2", HCB2_LEN, HCB2_CW),
            ("ASF_HCB_3", HCB3_LEN, HCB3_CW),
            ("ASF_HCB_4", HCB4_LEN, HCB4_CW),
            ("ASF_HCB_5", HCB5_LEN, HCB5_CW),
            ("ASF_HCB_6", HCB6_LEN, HCB6_CW),
            ("ASF_HCB_7", HCB7_LEN, HCB7_CW),
            ("ASF_HCB_8", HCB8_LEN, HCB8_CW),
            ("ASF_HCB_9", HCB9_LEN, HCB9_CW),
            ("ASF_HCB_10", HCB10_LEN, HCB10_CW),
            ("ASF_HCB_11", HCB11_LEN, HCB11_CW),
        ]
    }

    /// Roundtrip the shortest entry of every ASF codebook through
    /// `huff_decode`. Pairs with `all_asf_tables_decode_last_entry` for
    /// coverage at both ends of the bit-width range.
    #[test]
    fn all_asf_tables_decode_shortest_entry() {
        for (name, lens, cws) in all_asf_tables() {
            let (sym_idx, &min_len) = lens
                .iter()
                .enumerate()
                .min_by_key(|&(_, &l)| l)
                .expect("non-empty codebook");
            let cw = cws[sym_idx];

            let mut bw = BitWriter::new();
            bw.write_u32(cw, min_len as u32);
            bw.align_to_byte();
            let bytes = bw.finish();
            let mut br = BitReader::new(&bytes);
            let got = huff_decode(&mut br, lens, cws)
                .unwrap_or_else(|e| panic!("{name}: decode failed at sym_idx={sym_idx}: {e:?}"));
            assert_eq!(
                got as usize, sym_idx,
                "{name}: decoded {got}, expected {sym_idx} (cw=0x{cw:x}, len={min_len})"
            );
        }
    }

    /// Roundtrip the last entry (often a long codeword at the tail) of
    /// every ASF codebook.
    #[test]
    fn all_asf_tables_decode_last_entry() {
        for (name, lens, cws) in all_asf_tables() {
            let last = lens.len() - 1;
            let l = lens[last];
            let cw = cws[last];

            let mut bw = BitWriter::new();
            bw.write_u32(cw, l as u32);
            bw.align_to_byte();
            let bytes = bw.finish();
            let mut br = BitReader::new(&bytes);
            let got = huff_decode(&mut br, lens, cws)
                .unwrap_or_else(|e| panic!("{name}: decode failed for last entry: {e:?}"));
            assert_eq!(
                got as usize, last,
                "{name}: decoded {got}, expected {last} (cw=0x{cw:x}, len={l})"
            );
        }
    }

    #[test]
    fn tree_decode_matches_the_table_scan_on_every_asf_codebook() {
        let mut books: Vec<(&'static [u8], &'static [u32])> = vec![
            (HCB_SCALEFAC_LEN, HCB_SCALEFAC_CW),
            (HCB_SNF_LEN, HCB_SNF_CW),
        ];
        for cb in 1..=11 {
            let h = asf_hcb(cb).unwrap();
            books.push((h.len, h.cw));
        }
        for (lens, cws) in books {
            // Every codeword decodes to its own index …
            for (i, (&l, &cw)) in lens.iter().zip(cws).enumerate() {
                let mut bw = BitWriter::new();
                bw.write_u32(cw, l as u32);
                bw.write_u32(0, 24);
                bw.align_to_byte();
                let bytes = bw.finish();
                let a = huff_decode(&mut BitReader::new(&bytes), lens, cws).unwrap();
                let b = huff_decode_scan(&mut BitReader::new(&bytes), lens, cws).unwrap();
                assert_eq!(a, b);
                assert_eq!(a as usize, i);
            }
            // … and arbitrary bit patterns agree, errors included.
            let mut seed = 0x2545_F491u32;
            for _ in 0..2000 {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let bytes = seed.to_be_bytes();
                let mut ra = BitReader::new(&bytes);
                let mut rb = BitReader::new(&bytes);
                let a = huff_decode(&mut ra, lens, cws).ok();
                let b = huff_decode_scan(&mut rb, lens, cws).ok();
                assert_eq!(a, b, "pattern {seed:08x}");
            }
        }
    }
}
