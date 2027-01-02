//! `M6MNAND.BIN`, written by `firmware/rescue`: every page of the M6M's NAND w/ its spare bytes. tells what's in there &
//! gets the calibration out of it w/o stock's FTL

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use dp2m_emu::image::{C78_LEN, CameraModel};

use crate::rescue::{self, NAND_LEN, NandDump, REGIONS, SEC, be32};

const DATA: usize = 2048;
const PAGE: usize = DATA + 64;
const PAGES: usize = 64;
/// in the file
const BLOCK: usize = PAGES * PAGE;
const TRAILER: usize = 512;
const BAD_MAX: usize = 120;
/// what the FTL has of the 1st zone, the numbers start from 0 again in the next one (DP1M `0xA012C1E8`: 446 + 1 blocks
/// aren't its)
const FTL: std::ops::Range<usize> = 447..1024;

/// room for the M6M: 3 times 148 blocks from 1 on, the first 64 good ones are used
const COPIES: usize = 3;
const COPY_LEN: usize = 148;
/// the image's first 128 KB, only 512 B of it get written (block 0)
const IPL_LEN: usize = 0x2_0000;

pub struct Nand<'a> {
    pages: &'a [u8],
    pub model: u32,
    blocks: usize,
    /// pages that can't be read in blocks that aren't marked bad, `block * 64 + page`. `n` may be more
    bad: Vec<u32>,
    n: u32,
}

fn be16(b: &[u8], off: usize) -> u16 {
    u16::from_be_bytes([b[off], b[off + 1]])
}

/// stock's test for a bad block (DP1M `0xA012B854`)
fn mark(spare: &[u8]) -> bool {
    spare[..2] != [0xFF; 2] || spare[5].count_ones() < 7
}

/// SmartMedia style: `0b00010 <10 bit block> <parity>` at 6 & again at 11, same rules as stock (DP1M `0xA012B7F4`)
fn logical(spare: &[u8]) -> Option<u16> {
    let (a, b) = (be16(spare, 6), be16(spare, 11));
    let ok = |v: u16| v & 0x1001 == 0x1001;
    let v = match (a, b) {
        _ if a == b && a & 0x1000 != 0 || ok(a) => a,
        _ if ok(b) => b,
        _ => return None,
    };
    Some((v & 0x7FF) >> 1)
}

impl<'a> Nand<'a> {
    pub fn is_dump(raw: &[u8]) -> bool {
        raw.len() > TRAILER && raw[raw.len() - TRAILER..].starts_with(b"D2NR")
    }

    pub fn parse(raw: &'a [u8]) -> Result<Self, String> {
        if !Self::is_dump(raw) {
            return Err("not an M6MNAND.BIN dump, or the copy got interrupted".into());
        }
        let (pages, t) = raw.split_at(raw.len() - TRAILER);
        let blocks = be32(t, 12) as usize;
        if be32(t, 4) != 1 || ![1024, 2048].contains(&blocks) || be32(t, 16) as usize != PAGE || pages.len() != blocks * BLOCK {
            return Err("unknown kind of M6MNAND.BIN".into());
        }
        if crc32fast::hash(pages) != be32(t, 20) {
            return Err("NAND dump CRC mismatch, copy it from the card again".into());
        }
        let n = be32(t, 24);
        let bad = (0..BAD_MAX.min(n as usize)).map(|i| be32(t, 28 + 4 * i)).collect();
        Ok(Self { pages, model: be32(t, 8), blocks, bad, n })
    }

    fn page(&self, block: usize, page: usize) -> (&'a [u8], &'a [u8]) {
        self.pages[block * BLOCK + page * PAGE..][..PAGE].split_at(DATA)
    }

    fn marked(&self, block: usize) -> bool {
        mark(self.page(block, 0).1) || mark(self.page(block, 1).1)
    }

    /// the blocks the chip's ROM starts, from block 0
    fn start(&self) -> Option<Vec<usize>> {
        let ipl = self.page(0, 0).0;
        let list: Vec<usize> = ipl[0x200..0x280].chunks(2).map(|b| usize::from(be16(b, 0))).collect();
        let fine = list.is_sorted_by(|a, b| a < b) && list[0] > 0 && list[63] < self.blocks;
        (ipl.starts_with(b"FUJITSU!") && fine).then_some(list)
    }

    fn body(&self, list: &[usize]) -> Vec<u8> {
        list.iter().flat_map(|&b| (0..PAGES).flat_map(move |p| self.page(b, p).0)).copied().collect()
    }

    /// logical -> physical, 1st zone. 2 of the same: stock takes the first & erases the other one
    fn map(&self) -> BTreeMap<usize, usize> {
        let mut map = BTreeMap::new();
        for b in FTL {
            if let Some(l) = logical(self.page(b, 0).1).filter(|_| !self.marked(b)) {
                map.entry(usize::from(l)).or_insert(b);
            }
        }
        map
    }

    /// same bytes as in `M6MCAL.BIN`, & its counts of sectors that can't be read
    pub fn calibration(&self) -> Result<(Vec<u8>, [u32; 8]), String> {
        let map = self.map();
        let (cam1, cam2) = (REGIONS[4].2 / 256, REGIONS[5].2 / 256);
        let cams: Vec<usize> =
            map.iter().filter(|&(_, &b)| rescue::camfile_len(self.page(b, 0).0).is_some()).map(|(&l, _)| l).collect();
        // the area starts somewhere in the first few blocks, so a camfile that's alone can only be one of the 2
        let base = match cams[..] {
            [a, b] if b - a == cam2 - cam1 && a >= cam1 => a - cam1,
            [a] if a >= cam2 => a - cam2,
            [a] if a >= cam1 => a - cam1,
            _ => return Err(format!("camfile expected twice in the NAND's calibration area, got logical blocks {cams:?}")),
        };
        let mut data = vec![0xFF; NAND_LEN];
        let mut bad = [0; 8];
        for (i, &(_, _, first, cnt)) in REGIONS.iter().enumerate() {
            for sec in first..first + cnt {
                let out = &mut data[sec * SEC..][..SEC];
                let Some(&b) = map.get(&(base + sec / 256)) else {
                    out.fill(0); // stock does that as well
                    continue;
                };
                let p = sec % 256 / 4;
                out.copy_from_slice(&self.page(b, p).0[sec % 4 * SEC..][..SEC]);
                bad[i] += u32::from(self.bad.contains(&((b * PAGES + p) as u32)));
            }
        }
        Ok((data, bad))
    }
}

/// M6M images a firmware file brings along
fn images(path: &Path, fw: &[u8]) -> Result<Vec<(u32, String)>, String> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let crc = |at: usize| crc32fast::hash(&fw[at + IPL_LEN..at + C78_LEN]);
    match CameraModel::from_pkg_bytes(fw) {
        Some(m) if fw.len() == m.pkg_len() => {
            Ok(vec![(crc(m.s3_off()), format!("M6M of {name}")), (crc(0x80), format!("updater of {name}, for 2/2"))])
        }
        _ if fw.len() == C78_LEN && fw.starts_with(b"FUJITSU!") => Ok(vec![(crc(0), name.into_owned())]),
        _ => Err(format!("{}: neither a DPxMVxxx.bin package nor a C7xFRM.bin", path.display())),
    }
}

fn report(nand: &Nand, known: &[(u32, String)], log: &mut String) {
    let marked: Vec<usize> = (1..nand.blocks).filter(|&b| nand.marked(b)).collect();
    let _ = writeln!(log, "DP{}M, {} blocks, marked bad: {marked:?}", nand.model, nand.blocks);
    let list: Vec<String> = nand.bad.iter().map(|p| format!("{}/{}", p / 64, p % 64)).collect();
    let _ = writeln!(log, "  {} pages that can't be read {}", nand.n, list.join(" "));
    let start = nand.start();
    if start.is_none() {
        let _ = writeln!(log, "  block 0 doesn't say which M6M starts");
    }
    for c in 0..COPIES {
        let room = 1 + c * COPY_LEN..1 + (c + 1) * COPY_LEN;
        let used = start.as_ref().filter(|l| room.contains(&l[0]));
        let list = used.cloned().unwrap_or_else(|| room.filter(|&b| !nand.marked(b)).take(64).collect());
        let body = nand.body(&list);
        let crc = crc32fast::hash(&body);
        let what = match known.iter().find(|k| k.0 == crc) {
            _ if body.iter().all(|&b| b == 0xFF) => "blank".into(),
            Some((_, name)) => format!("crc32 {crc:08x}, {name}"),
            None => format!("crc32 {crc:08x}"),
        };
        let (a, b) = (list.first().copied().unwrap_or(0), list.last().copied().unwrap_or(0));
        let _ = writeln!(log, "  copy {}, blocks {a}-{b}: {what}{}", c + 1, if used.is_some() { " <- starts" } else { "" });
    }
}

pub fn run(file: &Path, fw: &[PathBuf], cal: Option<&Path>) -> Result<(), String> {
    let read = |p: &Path| fs::read(p).map_err(|e| format!("read {}: {e}", p.display()));
    let raw = read(file)?;
    let nand = Nand::parse(&raw)?;
    let mut known = Vec::new();
    for p in fw {
        known.extend(images(p, &read(p)?)?);
    }
    let mut log = String::new();
    report(&nand, &known, &mut log);
    print!("{log}");

    let mine = NandDump::parse(&raw)?;
    println!("  calibration found");
    if let Some(p) = cal {
        let cal = read(p)?;
        for (name, same) in mine.same(&NandDump::parse(&cal)?) {
            println!("    {name}: {}", if same { "same as in M6MCAL.BIN" } else { "NOT the same as in M6MCAL.BIN" });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn logical_block_numbers_like_stock() {
        let spare = |a: u16, b: u16| {
            let mut s = [0xFF; 16];
            s[6..8].copy_from_slice(&a.to_be_bytes());
            s[11..13].copy_from_slice(&b.to_be_bytes());
            logical(&s)
        };
        assert_eq!(spare(0x100A, 0x100A), Some(5)); // the way stock writes them, no parity
        assert_eq!(spare(0xFFFF, 0xFFFF), Some(0x3FF)); // blank, nobody asks for that one
        assert_eq!(spare(0x100B, 0x0000), Some(5));
        assert_eq!(spare(0x0000, 0x100B), Some(5));
        assert_eq!(spare(0x100A, 0x100C), None);
        assert_eq!(spare(0, 0), None);
    }

    #[test]
    fn refuses_what_isnt_a_whole_dump() {
        let mut d = vec![0xFF; 1024 * BLOCK];
        let crc = crc32fast::hash(&d);
        for v in [u32::from_be_bytes(*b"D2NR"), 1, 1, 1024, PAGE as u32, crc] {
            d.extend(v.to_be_bytes());
        }
        d.resize(1024 * BLOCK + TRAILER, 0);
        let nand = Nand::parse(&d).unwrap();
        assert!(nand.start().is_none() && nand.calibration().is_err());
        assert!(Nand::parse(&d[..d.len() - SEC]).is_err());
        d[5] ^= 1;
        assert!(Nand::parse(&d).is_err());
    }
}
