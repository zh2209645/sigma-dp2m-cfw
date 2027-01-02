use super::common;

use std::cell::{Cell, RefCell};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::rc::Rc;
use std::sync::OnceLock;

use dp2m_emu::arm9::{Cpu, HookAction};
use dp2m_emu::image::CameraModel;
use dp2m_emu::sim::Camera;

const SCREEN_LV: u32 = 0x15;
const SCREEN_DOOM: u32 = 0x21;
const SEC: usize = 512;
const NAND_LEN: usize = 0x4E00 * SEC;
const NOR_BUF: u32 = 0xA531_32C0;
const K0_OK: u32 = 3 << 30;
const K0_MENU: u32 = 3 << 20;
const SEM_POWER: u32 = 0x16;

/// of the chip: a page w/ its spare bytes, & 64 of them
const PAGE: usize = 2048 + 64;
const BLOCK: usize = 64 * PAGE;
const BLOCKS: usize = 1024;
const RAW_LEN: usize = BLOCKS * BLOCK;
/// M6M image w/o its first 128 KB, as it's stored from block 1, 149 or 297 on
const IPL_LEN: usize = 0x2_0000;

/// addresses in [DP1M, DP2M, DP3M] order
struct Stock {
    key0: u32,
    nand_dev: u32,
    nand_read: u32,
    /// FTL erase / write, the self-healing read, the M5 NOR write & the CSIO lock (only stock's transfer function
    /// gives it back, so anyone else who takes it blocks every later M5 command)
    forbidden: [u32; 6],
    /// a page & its spare w/ stock's lock. the rest of the driver is at fixed distances from it
    nand_page: u32,
    sem_get: u32,
    link_get: u32,
    csio_lock: u32,
    /// `u16` user count of the M5 link
    link_users: u32,
    link_power_on: u32,
    m5_xfer: u32,
    twai_flg: u32,
}

const fn stock(model: CameraModel) -> Stock {
    match model {
        CameraModel::Dp1m => Stock {
            key0: 0xA07F_B16C, nand_dev: 0xA07A_FBE4, nand_read: 0xA012_CDE0,
            forbidden: [0xA012_CDFC, 0xA012_CF10, 0xA002_067C, 0xA002_06E0, 0xA001_D732, 0xA007_6B14],
            nand_page: 0xA012_C4C8, sem_get: 0xA007_3830, link_get: 0xA001_D5EE,
            csio_lock: 0xA07F_3F10, link_users: 0xA07A_FAB6, link_power_on: 0xA001_D594, m5_xfer: 0xA001_DEC0, twai_flg: 0xA007_360C,
        },
        CameraModel::Dp2m => Stock {
            key0: 0xA07F_AA1C, nand_dev: 0xA07A_F494, nand_read: 0xA012_CBC8,
            forbidden: [0xA012_CBE4, 0xA012_CCF8, 0xA002_0454, 0xA002_04B8, 0xA001_D562, 0xA007_6900],
            nand_page: 0xA012_C2B0, sem_get: 0xA007_361C, link_get: 0xA001_D41E,
            csio_lock: 0xA07F_37C0, link_users: 0xA07A_F366, link_power_on: 0xA001_D3C4, m5_xfer: 0xA001_DCF0, twai_flg: 0xA007_33F8,
        },
        CameraModel::Dp3m => Stock {
            key0: 0xA07F_B54C, nand_dev: 0xA07A_FFC4, nand_read: 0xA012_D0E8,
            forbidden: [0xA012_D104, 0xA012_D218, 0xA002_0960, 0xA002_09C4, 0xA001_DA16, 0xA007_6E1C],
            nand_page: 0xA012_C7D0, sem_get: 0xA007_3B38, link_get: 0xA001_D8D2,
            csio_lock: 0xA07F_42F0, link_users: 0xA07A_FE96, link_power_on: 0xA001_D878, m5_xfer: 0xA001_E1A4, twai_flg: 0xA007_3914,
        },
    }
}

/// GPIO behind stock's M5 ready check (bit 1 of both; not ready = 1 & 0) & its power bit (2)
const M5_LINE: u32 = 0x9000_1000;
const M5_LINE2: u32 = 0x9000_1044;
const M5_POWER: u32 = 0x9000_1028;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn dp2m(args: &[&std::ffi::OsStr]) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_dp2m")).current_dir(root()).args(args).output().expect("run dp2m");
    (out.status.success(), String::from_utf8_lossy(&[out.stdout, out.stderr].concat()).into_owned())
}

fn tmp(name: &str) -> PathBuf {
    let p = std::env::temp_dir().join(format!("dp2m-rescue-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&p).expect("mkdir tmp");
    p
}

fn applet() -> &'static [u8] {
    static APP: OnceLock<Vec<u8>> = OnceLock::new();
    APP.get_or_init(|| {
        let dir = tmp("applet");
        let (ok, log) = dp2m(&["rescue".as_ref(), "applet".as_ref(), "--out".as_ref(), dir.as_ref()]);
        assert!(ok, "rescue applet: {log}");
        let bin = std::fs::read(dir.join("DOOM.BIN")).expect("read DOOM.BIN");
        let _ = std::fs::remove_dir_all(&dir);
        bin
    })
}

/// a NAND w/ a camfile & AdjustData in both copies, noise elsewhere
fn nand() -> Vec<u8> {
    let mut d: Vec<u8> = (0..NAND_LEN as u32).map(|i| (i.wrapping_mul(0x9E37_79B1) >> 24) as u8).collect();
    let mut cam = vec![0xFFu8; 0x1C00 * SEC];
    let n = 0x26_9F00usize;
    cam[..4].copy_from_slice(&(n as u32).to_be_bytes());
    cam[4..8].copy_from_slice(b"FCMb");
    for (i, b) in cam[8..4 + n].iter_mut().enumerate() {
        *b = (i as u32).wrapping_mul(0x85EB_CA6B).to_be_bytes()[0];
    }
    for c in [0x400, 0x2000] {
        d[c * SEC..(c + 0x1C00) * SEC].copy_from_slice(&cam);
    }
    d.copy_within(0x200 * SEC..0x210 * SEC, 0x300 * SEC);
    d
}

/// where the FTL put block `k` of the calibration, not in order
fn block_of(k: usize, marked: &[usize]) -> usize {
    let free: Vec<usize> = (447..BLOCKS).filter(|b| !marked.contains(b)).collect();
    free[(k * 37 + 5) % free.len()]
}

/// all of the chip. `m6m` starts from copy `copy`, the calibration is in `block_of`
fn chip(m6m: &[u8], copy: usize, cal: &[u8], marked: &[usize]) -> Vec<u8> {
    let mut d = vec![0xFF; RAW_LEN];
    let mut put = |b: usize, data: &[u8], spare: &[u8]| {
        for (p, s) in data.chunks(2048).enumerate() {
            let at = &mut d[b * BLOCK + p * PAGE..][..PAGE];
            at[..s.len()].copy_from_slice(s);
            at[2048..2048 + spare.len()].copy_from_slice(spare);
        }
    };
    for &b in marked {
        put(b, &[0; 4096], &[0]);
    }
    let mut good = (1 + copy * 148..).filter(|b| !marked.contains(b));
    let mut ipl = m6m[..0x200].to_vec();
    // spare bytes: on a real DP1M these have a number as well, one the calibration uses too
    let rest = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x10, 0x40, 0, 0, 0, 0x10, 0x40];
    for k in 1..=64 {
        let b = good.next().unwrap();
        put(b, &m6m[k * IPL_LEN..][..IPL_LEN], &rest);
        ipl.extend((b as u16).to_be_bytes());
    }
    put(0, &ipl, &rest);
    for (k, data) in cal.chunks(256 * SEC).enumerate() {
        let mut spare = [0xFF; 16];
        let tag = (0x1000 | ((k as u16 + 1) << 1)).to_be_bytes();
        spare[6..8].copy_from_slice(&tag);
        spare[11..13].copy_from_slice(&tag);
        put(block_of(k, marked), data, &spare);
    }
    d
}

/// what the M5 of that camera would send: VA 0x40000..0x840000
fn nor(firm: &[u8], nand: &[u8]) -> Vec<u8> {
    let mut d = firm[0x4080..0x80_4080].to_vec();
    let n = u32::from_be_bytes(nand[0x400 * SEC..0x400 * SEC + 4].try_into().unwrap()) as usize + 4;
    d[0xC_0000..0x44_0000].fill(0);
    d[0xC_0000..0xC_0000 + n.next_multiple_of(0x1_0000)].fill(0xFF);
    d[0xC_0000..0xC_0000 + n].copy_from_slice(&nand[0x400 * SEC..0x400 * SEC + n]);
    d[0x7C_6000..0x7C_8000].copy_from_slice(&nand[0x200 * SEC..0x210 * SEC]);
    d
}

#[derive(Clone, Copy, PartialEq)]
enum M5 {
    Alive,
    Dead,
    /// refuses the command
    Refuses,
    /// takes the command, but the data never arrives
    NoData,
    /// like Skip, & the card has no room for all of the chip
    FullCard,
    /// busy line up, so stock's link task never gives the lock back
    Stuck,
    /// MENU on the page that offers the dump
    Skip,
}

struct Run {
    cam: Camera,
    /// M5 power-ups, NOR dump commands
    powered: u32,
    dumps: u32,
}

/// stock's own driver & FTL run on top of the chip, this is only what they see of it. `dead`: sectors of the chip w/ bit
/// errors its ECC can't fix
fn plug_in(c: &mut Cpu, st: &Stock, chip: &Rc<[u8]>, dead: &[usize]) {
    let at = |va: u32| va.wrapping_add(st.nand_page - 0xA012_C4C8); // DP1M's addresses
    let (row, last) = (Rc::new(Cell::new((0, 0))), Rc::new(Cell::new((0, 0))));
    let n = Rc::clone(&row);
    c.add_hook(at(0xA012_D008), move |c| {
        n.set((c.r[0] as usize, c.r[1] as usize)); // block & page -> address
        HookAction::Continue
    });
    c.add_hook(at(0xA014_0AE4), |_| HookAction::Return(None)); // address -> chip
    c.add_hook(at(0xA014_0858), |_| HookAction::Return(Some(0))); // ready
    let (d, n) = (Rc::clone(chip), Rc::clone(&row));
    c.add_hook(at(0xA014_0B60), move |c| {
        let (b, p) = n.get();
        c.write_bytes(c.r[0], &d[(b * 64 + p) * PAGE + 2048..][..64]);
        HookAction::Return(None)
    });
    let (d, n, l) = (Rc::clone(chip), Rc::clone(&row), Rc::clone(&last));
    c.add_hook(at(0xA012_D90C), move |c| {
        let (b, p) = n.get();
        let (data, spare) = d[(b * 64 + p) * PAGE..][..PAGE].split_at(2048);
        c.write_bytes(c.r[0], data);
        c.write_bytes(c.r[1], spare);
        l.set((c.r[0], (b * 64 + p) * 4));
        n.set((b, p + 1)); // the chip goes on by itself if it's told to
        HookAction::Return(None)
    });
    let dead = dead.to_vec();
    c.add_hook(at(0xA012_ABDC), move |c| {
        let (dst, first) = last.get();
        let sec = first + ((c.r[3] - dst) as usize / SEC);
        HookAction::Return(Some(if dead.contains(&sec) { 0x3D } else { 0 }))
    });
    c.add_hook(at(0xA012_90F4), |c| {
        c.w16(0x8000_0000, 0xADF1); // maker & device
        HookAction::Continue
    });
    for va in [0xA012_C1E8, 0xA014_0984] {
        let r = c.call(at(va), &[], &[], 0xA1E0_0000, 50_000_000).expect("stock's NAND start-up").0;
        assert!(va == 0xA012_C1E8 || r == 0, "stock's NAND start-up: {r:#x}");
    }
}

/// `dead`: see `plug_in`
fn run(model: CameraModel, chip: &Rc<[u8]>, nor: &[u8], dead: &[usize], m5: M5) -> Option<Run> {
    let built = common::built_model(model)?;
    let st = stock(model);
    let mut cam = Camera::from_package(&built.pkg).expect("boot simulator");
    cam.mount_sd_file("DOOM.BIN", applet().to_vec());
    cam.cpu_mut().set_write_watch(Some((0xA000_0000, 0xA017_9000)));
    if m5 == M5::FullCard {
        cam.set_sd_room(20_000_000);
    }

    let (powered, dumps, end) = (Rc::new(Cell::new(0u32)), Rc::new(Cell::new(0u32)), Rc::new(Cell::new(false)));
    let broken = Rc::new(RefCell::new(Vec::<String>::new()));
    {
        let c = cam.cpu_mut();
        let low = [0x3158, 0x2EE0, 0x2BA8].map(|d| st.nand_page - d);
        for va in st.forbidden.into_iter().chain(low) {
            let broken = Rc::clone(&broken);
            c.add_hook(va, move |c| {
                // live view takes the lock for other CSIO channels, the M5 is on 0
                if va != st.forbidden[5] || c.r[0] == 0 {
                    broken.borrow_mut().push(format!("reached {va:#010x} from {:#010x}", c.r[14]));
                }
                HookAction::Return(Some(0))
            });
        }
        plug_in(c, &st, chip, dead);
        let broken2 = Rc::clone(&broken);
        c.add_hook(st.nand_read, move |c| {
            let (sec, cnt, dst) = (c.r[1] as usize, c.r[2] as usize, c.r[3]);
            if c.r[0] != st.nand_dev || cnt == 0 || cnt > 128 || (sec + cnt) * SEC > NAND_LEN || dst % 32 != 0 && cnt > 1 {
                broken2.borrow_mut().push(format!("nand_read({:#x}, {sec:#x}, {cnt:#x}, {dst:#x})", c.r[0]));
            }
            HookAction::Continue
        });
        let (broken2, end2) = (Rc::clone(&broken), Rc::clone(&end));
        c.add_hook(st.nand_page, move |c| {
            let (b, p, dst, spare) = (c.r[0] as usize, c.r[1] as usize, c.r[3], c.r32(c.r[13]));
            if b >= BLOCKS || p >= 64 || spare != dst + 2048 || dst % 32 != 0 {
                broken2.borrow_mut().push(format!("nand_page({b}, {p}, {dst:#x}, {spare:#x})"));
            }
            if m5 == M5::Skip && (b, p) == (BLOCKS - 1, 63) || m5 == M5::FullCard {
                end2.set(true);
            }
            HookAction::Continue
        });
        if m5 == M5::Stuck {
            let (end, mut tries) = (Rc::clone(&end), 0);
            c.add_hook(st.sem_get, move |c| {
                let power = c.r[0] == SEM_POWER;
                tries += u32::from(power);
                end.set(end.get() || tries > 300);
                HookAction::Return(Some(if power { -50i32 as u32 } else { 0 }))
            });
            let broken = Rc::clone(&broken);
            c.add_hook(st.link_get, move |_| {
                broken.borrow_mut().push("waits for the M5 for good".into());
                HookAction::Return(Some(0))
            });
        }
        // stock's own link code runs against these registers, only the transfer itself is replaced
        c.w8(st.csio_lock, 0);
        c.w16(st.link_users, 0);
        c.w32(M5_LINE, 2);
        c.w32(M5_LINE2, if m5 == M5::Dead { 0 } else { 2 });
        c.w32(M5_POWER, if m5 == M5::Dead { 0 } else { 4 });
        let n = Rc::clone(&powered);
        c.add_hook(st.link_power_on, move |_| {
            n.set(n.get() + 1);
            HookAction::Return(None)
        });
        let (nor, n, broken) = (nor.to_vec(), Rc::clone(&dumps), Rc::clone(&broken));
        c.add_hook(st.m5_xfer, move |c| {
            n.set(n.get() + 1);
            let (tx, len, rx) = (c.r[0], c.r[1], c.r[2]);
            if (c.r8(tx), c.r8(tx + 1), len) != (0x8D, 0x73, 2) || c.r8(st.csio_lock) != 0 || c.r16(st.link_users) != 1 {
                broken.borrow_mut().push(format!("m5_xfer({:#x} {:#x}, {len}), lock {}", c.r8(tx), c.r8(tx + 1), c.r8(st.csio_lock)));
            }
            c.w8(rx, if m5 == M5::Refuses { 0xF8 } else { 0xF0 });
            if m5 == M5::Alive {
                c.write_bytes(NOR_BUF, &nor);
            }
            HookAction::Return(Some(0))
        });
        // stock's receiver sets bit 0x40 of flag 0x3E once the data is in
        let n = Rc::clone(&dumps);
        c.add_hook(st.twai_flg, move |c| {
            let arrived = (c.r[0], c.r[1]) == (0x3E, 0x40) && n.get() != 0 && m5 == M5::Alive;
            HookAction::Return(Some(if arrived { 0 } else { -50i32 as u32 }))
        });
    }
    // OK held from the menu, then a fresh press every 4th poll; MENU once there's nothing left to do
    let end2 = Rc::clone(&end);
    let used = Rc::new(Cell::new(false));
    cam.run_autonomous_open(SCREEN_DOOM, 7, 20_000_000_000, move |cpu: &mut Cpu, i| {
        // the link is held only while the applet waits for the M5 & copies
        used.set(used.get() || cpu.r16(st.link_users) != 0);
        let done = end2.get() || used.get() && cpu.r16(st.link_users) == 0;
        let key = if done { K0_MENU } else { K0_OK };
        cpu.w32(st.key0, if i % 4 == 0 { key } else { 0 });
    })
    .expect("rescue applet run");
    assert_eq!(*broken.borrow(), Vec::<String>::new(), "{}", model.name());
    assert!(cam.cpu().last_error.is_none(), "CPU error: {:?}", cam.cpu().last_error);
    assert!(cam.cpu().watch_hits.is_empty(), ".text writes: {:?}", cam.cpu().watch_hits);
    assert_eq!(cam.screen_id(), SCREEN_LV, "MENU leaves to live view");
    assert_eq!(cam.open_sd_fds(), 0);
    assert_eq!((cam.cpu().r8(st.csio_lock), cam.cpu().r16(st.link_users)), (0, 0), "M5 link given back");
    Some(Run { cam, powered: powered.get(), dumps: dumps.get() })
}

fn image(dir: &Path, fw: &[u8], nand: &[u8], nor: Option<&[u8]>) -> (bool, String) {
    let (f, n, o) = (dir.join("fw.bin"), dir.join("M6MCAL.BIN"), dir.join("M5NOR.BIN"));
    std::fs::write(&f, fw).unwrap();
    std::fs::write(&n, nand).unwrap();
    let mut args: Vec<&std::ffi::OsStr> =
        vec!["rescue".as_ref(), "image".as_ref(), f.as_ref(), "--nand".as_ref(), n.as_ref(), "--out".as_ref(), dir.as_ref()];
    if let Some(nor) = nor {
        std::fs::write(&o, nor).unwrap();
        args.extend::<[&std::ffi::OsStr; 2]>(["--nor".as_ref(), o.as_ref()]);
    }
    dp2m(&args)
}

/// what's in the chip according to `rescue nand`
fn look(dir: &Path, raw: &[u8], cal: &[u8], fw: &[&Path]) -> (bool, String) {
    let (r, c) = (dir.join("M6MNAND.BIN"), dir.join("cal.bin"));
    std::fs::write(&r, raw).unwrap();
    std::fs::write(&c, cal).unwrap();
    let mut args: Vec<&std::ffi::OsStr> = vec!["rescue".as_ref(), "nand".as_ref(), r.as_ref(), "--cal".as_ref(), c.as_ref()];
    for f in fw {
        args.extend::<[&std::ffi::OsStr; 2]>(["--fw".as_ref(), f.as_ref()]);
    }
    dp2m(&args)
}

fn full_flow(model: CameraModel) {
    let Some(built) = common::built_model(model) else {
        eprintln!("skipping {} (no stock firmware)", model.name());
        return;
    };
    let nand = nand();
    let nor = nor(&built.firm, &nand);
    let m6m = &built.pkg[model.s3_off()..][..IPL_LEN + 64 * IPL_LEN];
    let chip = Rc::from(chip(m6m, 1, &nand, &[152, 448, 1023]));
    let r = run(model, &chip, &nor, &[], M5::Alive).unwrap();
    assert_eq!((r.powered, r.dumps), (0, 1));

    let cal = r.cam.sd_file("M6MCAL.BIN").expect("M6MCAL.BIN on the card");
    assert_eq!(cal.len(), NAND_LEN + SEC);
    for (sec, cnt) in [(0, 4), (0x100, 4), (0x200, 0x10), (0x300, 0x10), (0x400, 0x1C00), (0x2000, 0x1C00), (0x3C00, 0x900), (0x4500, 0x900)] {
        assert!(cal[sec * SEC..(sec + cnt) * SEC] == nand[sec * SEC..(sec + cnt) * SEC], "sector {sec:#x}");
    }
    assert!(cal[4 * SEC..0x100 * SEC].iter().all(|&b| b == 0xFF), "gaps aren't read");
    assert!(r.cam.sd_file("M5NOR.BIN").expect("M5NOR.BIN on the card") == nor);
    let raw = r.cam.sd_file("M6MNAND.BIN").expect("M6MNAND.BIN on the card");
    assert!(raw.len() == RAW_LEN + SEC && raw[..RAW_LEN] == chip[..], "all of the chip");

    let dir = tmp(model.name());
    let pkg = dir.join("fw.bin");
    let (ok, log) = image(&dir, &built.pkg, &cal, Some(&nor));
    assert!(ok && log.contains("OK, only custom WB may differ"), "{log}");
    let be = std::fs::read(dir.join("m5nor-be.bin")).unwrap();
    let le = std::fs::read(dir.join("m5nor-le.bin")).unwrap();
    assert!(be[0x4_0000..] == nor[..0x7C_0000] && be[..0x4_0000] == nor[0x7C_0000..], "chip order");
    assert_eq!((&be[0x10_0004..0x10_0008], &le[0x10_0004..0x10_0008]), (&b"FCMb"[..], &b"CFbM"[..]));

    // the same w/o stock's FTL
    let (ok, log) = look(&dir, &raw, &cal, &[&pkg]);
    assert!(ok && log.contains("marked bad: [152, 448, 1023]") && log.contains("  0 pages that can't be read"), "{log}");
    assert!(log.contains("copy 1, blocks 1-64: blank\n") && log.contains("copy 3, blocks 297-360: blank\n"), "{log}");
    assert!(log.contains("copy 2, blocks 149-213: crc32 ") && log.contains("M6M of fw.bin <- starts"), "{log}");
    assert!(log.matches(": same as in M6MCAL.BIN").count() == 8, "{log}");
    let (ok, log) = image(&dir, &built.pkg, &raw, None);
    assert!(ok && std::fs::read(dir.join("m5nor-be.bin")).unwrap() == be, "{log}");

    let other = if model == CameraModel::Dp2m { "data/ref/DP1MV104.bin" } else { "data/DP2MV105.bin" };
    if let Ok(fw) = std::fs::read(root().join(other)) {
        let (ok, log) = image(&dir, &fw, &cal, None);
        assert!(!ok && log.contains("the NAND dump is from"), "{log}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn dump_and_image_round_trip_dp1m() {
    full_flow(CameraModel::Dp1m);
}

#[test]
fn dump_and_image_round_trip_dp2m() {
    full_flow(CameraModel::Dp2m);
}

#[test]
fn dump_and_image_round_trip_dp3m() {
    full_flow(CameraModel::Dp3m);
}

#[test]
fn dead_m5_still_leaves_a_usable_nand_dump() {
    without_nor(&[(M5::Dead, 1, 0), (M5::Skip, 0, 0), (M5::Stuck, 0, 0)]);
}

#[test]
fn m5_w_o_a_nor_dump_still_leaves_a_usable_nand_dump() {
    without_nor(&[(M5::Refuses, 0, 1), (M5::NoData, 0, 1)]);
}

#[test]
fn full_card_leaves_the_calibration() {
    let nand = nand();
    let chip = Rc::from(chip(&common::built_dp2m().pkg[CameraModel::Dp2m.s3_off()..], 0, &nand, &[]));
    let r = run(CameraModel::Dp2m, &chip, &[], &[], M5::FullCard).unwrap();
    let (cal, raw) = (r.cam.sd_file("M6MCAL.BIN").unwrap(), r.cam.sd_file("M6MNAND.BIN").unwrap());
    let dir = tmp("full");
    let (ok, log) = image(&dir, &common::built_dp2m().pkg, &cal, None);
    assert!(ok, "{log}");
    let (ok, log) = look(&dir, &raw, &cal, &[]);
    assert!(!ok && log.contains("the copy got interrupted"), "{log}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// how the M5 is, power-ups, NOR dump commands
fn without_nor(cases: &[(M5, u32, u32)]) {
    let nand = nand();
    let built = common::built_dp2m();
    let model = CameraModel::Dp2m;
    let chip = Rc::from(chip(&built.pkg[model.s3_off()..], 0, &nand, &[]));
    for &(m5, powered, dumps) in cases {
        // copy 1 of the camfile has a sector that can't be read. & the M6M, in page 3 of block 17. 300 is blank
        let (cam, m6m) = (block_of(0x500 / 256, &[]), 17);
        let r = run(model, &chip, &[], &[cam * 256, m6m * 256 + 3 * 4 + 1, 300 * 256], m5).unwrap();
        assert_eq!((r.powered, r.dumps), (powered, dumps));
        assert!(r.cam.sd_file("M5NOR.BIN").is_none());
        let cal = r.cam.sd_file("M6MCAL.BIN").expect("M6MCAL.BIN on the card");
        assert!(cal[0x4FF * SEC..0x500 * SEC] == nand[0x4FF * SEC..0x500 * SEC] && cal[0x500 * SEC..0x501 * SEC] == [0xFF; SEC]);
        let raw = r.cam.sd_file("M6MNAND.BIN").expect("M6MNAND.BIN on the card");
        // only the sectors themselves are missing, not the rest of the page
        let mut want = chip.to_vec();
        want[cam * BLOCK..][..SEC].fill(0xFF);
        want[m6m * BLOCK + 3 * PAGE + SEC..][..SEC].fill(0xFF);
        assert!(raw[..RAW_LEN] == want);

        let dir = tmp(&format!("dead-{}", m5 as u32));
        let (ok, log) = image(&dir, &built.pkg, &cal, Some(&nor(&built.firm, &nand)));
        assert!(ok && log.contains("copy 1 unusable, using copy 2") && log.contains("OK, only custom WB may differ"), "{log}");
        let (ok, log) = look(&dir, &raw, &cal, &[]);
        assert!(ok && log.contains(&format!("  2 pages that can't be read 17/3 {cam}/0\n")), "{log}");
        assert!(log.matches(": same as in M6MCAL.BIN").count() == 8, "the same sector is missing in both: {log}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
