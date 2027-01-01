//! An SD card (SDHC, block addressed) whose flash is a file: what the SD/MMC host finds in the slot.
//! It answers the commands of an SD memory card in SD mode, enough for ESP-IDF's sdmmc_card_init
//! (v4.4: CMD0, 8, ACMD41, CMD2, 3, 9, 7, ACMD51, CMD13) and for FatFs on top of it (CMD17/18, 24/25, 12).
//! A card that is not an SDIO card does not answer CMD5 and CMD52. A new file is made FAT32, one volume
//! with no partition table, as a card bought in a shop mounts.
use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};

pub const SECTOR: usize = 512;
/// What follows the response on the data line.
#[derive(Debug, PartialEq, Eq)]
pub enum Phase { None, Read(Vec<u8>), Write { lba: u64, bytes: usize } }

pub struct SdCard { file: File, pub sectors: u64, rca: u16, app: bool, state: u32, pub reads: u64, pub writes: u64 }

const IDLE: u32 = 0; const READY: u32 = 1; const IDENT: u32 = 2; const STBY: u32 = 3; const TRAN: u32 = 4;
const RCA: u16 = 0x5457;   // "TW"

impl SdCard {
    /// Opens the image; a file that is not there is made, `new_mb` MB of FAT32 (sparse: it takes what was written).
    pub fn open(path: &str, new_mb: u64) -> Result<(SdCard, bool), String> {
        let fresh = !std::path::Path::new(path).exists();
        let mut file = std::fs::OpenOptions::new().read(true).write(true).create(true).truncate(false).open(path).map_err(|e| format!("{path}: {e}"))?;
        if fresh {
            if !(64..=32768).contains(&new_mb) { return Err(format!("a new card of {new_mb} MB: 64 to 32768")); }
            file.set_len(new_mb * 1024 * 1024).map_err(|e| format!("{path}: {e}"))?;
            format_fat32(&mut file, new_mb * 2048).map_err(|e| format!("{path}: {e}"))?;
        }
        let len = file.metadata().map_err(|e| format!("{path}: {e}"))?.len();
        if len < 64 * 1024 * 1024 || len % SECTOR as u64 != 0 { return Err(format!("{path}: {len} bytes is not a card image (whole sectors, 64 MB at least)")); }
        Ok((SdCard { file, sectors: len / SECTOR as u64, rca: 0, app: false, state: IDLE, reads: 0, writes: 0 }, fresh))
    }
    fn status(&self) -> u32 { (self.state << 9) | (1 << 8) | ((self.app as u32) << 5) }
    fn wide(v: u128) -> [u32; 4] { [v as u32, (v >> 32) as u32, (v >> 64) as u32, (v >> 96) as u32] }
    fn cid(&self) -> [u32; 4] {
        let name = u128::from_be_bytes(*b"\0\0\0\0\0\0\0\0\0\0\0TWIN ");
        Self::wide((0x54u128 << 120) | (0x5457u128 << 104) | (name << 64) | (0x10u128 << 56) | (0x2027_0101u128 << 24) | ((((27u128) << 4) | 1) << 8) | 1)
    }
    fn csd(&self) -> [u32; 4] {   // CSD version 2.0: C_SIZE counts 512 KiB
        let c_size = (self.sectors / 1024).saturating_sub(1) as u128 & 0x3f_ffff;
        Self::wide((1u128 << 126) | (0x0eu128 << 112) | (0x32u128 << 96) | (0x5b5u128 << 84) | (9u128 << 80) | (c_size << 48)
                   | (1u128 << 46) | (0x7fu128 << 39) | (2u128 << 26) | (9u128 << 22) | 1)
    }
    /// A command with its argument; `bytes`: what the host will move on the data line. None: the card is silent.
    pub fn command(&mut self, index: u8, arg: u32, bytes: usize) -> (Option<[u32; 4]>, Phase) {
        let app = std::mem::take(&mut self.app);
        let mine = (arg >> 16) as u16 == self.rca;
        let r1 = |c: &SdCard| Some([c.status(), 0, 0, 0]);
        match (index, app) {
            (0, _) => { self.state = IDLE; self.rca = 0; (Some([0; 4]), Phase::None) }
            (8, _) => (Some([arg & 0xfff, 0, 0, 0]), Phase::None),
            (55, _) if mine => { self.app = true; (r1(self), Phase::None) }
            (41, true) => { self.state = READY; (Some([0xc0ff_8000, 0, 0, 0]), Phase::None) }       // powered up, SDHC
            (2, _) => { self.state = IDENT; (Some(self.cid()), Phase::None) }
            (3, _) => { self.rca = RCA; self.state = STBY; (Some([((RCA as u32) << 16) | (self.status() & 0x1fff), 0, 0, 0]), Phase::None) }
            (9, _) if mine => (Some(self.csd()), Phase::None),
            (10, _) if mine => (Some(self.cid()), Phase::None),
            (7, _) => { let was = r1(self); self.state = if mine { TRAN } else { STBY }; (if mine { was } else { None }, Phase::None) }   // the state it was in
            (13, true) => (r1(self), Phase::Read(vec![0; bytes.max(64)])),                            // the SD status
            (13, false) if mine => (r1(self), Phase::None),
            (51, true) => (r1(self), Phase::Read(vec![0x00, 0x05, 0, 0, 0, 0, 0, 0])),                // SCR: spec 1.0, 1 and 4 bit
            (6, true) | (42, true) | (23, true) => (r1(self), Phase::None),
            (6, false) => (r1(self), Phase::Read(vec![0; bytes.max(64)])),                            // no function to switch to
            (12, _) | (16, _) | (23, _) | (32, _) | (33, _) | (38, _) => (r1(self), Phase::None),
            (17, _) | (18, _) => {
                let mut data = vec![0u8; bytes];
                let at = arg as u64;
                if at < self.sectors && self.file.seek(SeekFrom::Start(at * SECTOR as u64)).is_ok() {
                    let most = (((self.sectors - at) * SECTOR as u64).min(bytes as u64)) as usize;
                    let _ = self.file.read_exact(&mut data[..most]);
                }
                self.reads += (bytes / SECTOR) as u64;
                (r1(self), Phase::Read(data))
            }
            (24, _) | (25, _) => (r1(self), Phase::Write { lba: arg as u64, bytes }),
            _ => (None, Phase::None),
        }
    }
    /// The data of a write command, whole.
    pub fn store(&mut self, lba: u64, data: &[u8]) {
        if lba >= self.sectors { return; }
        let most = (((self.sectors - lba) * SECTOR as u64).min(data.len() as u64)) as usize;
        if self.file.seek(SeekFrom::Start(lba * SECTOR as u64)).is_ok() { let _ = self.file.write_all(&data[..most]); }
        self.writes += (data.len() / SECTOR) as u64;
    }
}

/// FAT32 over the whole card, 4 KiB clusters, an empty root: the sectors that are not zero are written.
pub fn format_fat32(file: &mut File, sectors: u64) -> std::io::Result<()> {
    const RESERVED: u64 = 32; const PER_CLUSTER: u64 = 8;
    let fat = (sectors - RESERVED).div_ceil((256 * PER_CLUSTER + 2) / 2);
    let mut boot = [0u8; SECTOR];
    boot[..3].copy_from_slice(&[0xeb, 0x58, 0x90]);
    boot[3..11].copy_from_slice(b"MSDOS5.0");
    boot[11..13].copy_from_slice(&(SECTOR as u16).to_le_bytes());
    boot[13] = PER_CLUSTER as u8;
    boot[14..16].copy_from_slice(&(RESERVED as u16).to_le_bytes());
    boot[16] = 2;                                           // two FATs
    boot[21] = 0xf8;
    boot[24..26].copy_from_slice(&63u16.to_le_bytes());
    boot[26..28].copy_from_slice(&255u16.to_le_bytes());
    boot[32..36].copy_from_slice(&(sectors as u32).to_le_bytes());
    boot[36..40].copy_from_slice(&(fat as u32).to_le_bytes());
    boot[44..48].copy_from_slice(&2u32.to_le_bytes());      // the root's cluster
    boot[48..50].copy_from_slice(&1u16.to_le_bytes());      // FSInfo
    boot[50..52].copy_from_slice(&6u16.to_le_bytes());      // the copy of this sector
    boot[64] = 0x80; boot[66] = 0x29;
    boot[67..71].copy_from_slice(&0x2027_0101u32.to_le_bytes());
    boot[71..82].copy_from_slice(b"TWIN SD    ");
    boot[82..90].copy_from_slice(b"FAT32   ");
    boot[510] = 0x55; boot[511] = 0xaa;
    let mut info = [0u8; SECTOR];
    info[..4].copy_from_slice(&0x4161_5252u32.to_le_bytes());
    info[484..488].copy_from_slice(&0x6141_7272u32.to_le_bytes());
    info[488..496].copy_from_slice(&[0xff; 8]);             // free clusters and the next free one: not known
    info[510] = 0x55; info[511] = 0xaa;
    let mut table = [0u8; SECTOR];
    for (i, v) in [0x0fff_fff8u32, 0x0fff_ffff, 0x0fff_ffff].iter().enumerate() { table[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes()); }
    for (at, sector) in [(0, &boot), (1, &info), (6, &boot), (7, &info), (RESERVED, &table), (RESERVED + fat, &table)] {
        file.seek(SeekFrom::Start(at * SECTOR as u64))?;
        file.write_all(sector)?;
    }
    file.flush()
}

#[cfg(test)]
mod tests {
    use super::*;
    fn card(name: &str) -> (SdCard, String) {
        let path = std::env::temp_dir().join(format!("esp32sim-{}-{name}.img", std::process::id())).to_string_lossy().into_owned();
        let _ = std::fs::remove_file(&path);
        let (c, fresh) = SdCard::open(&path, 64).unwrap();
        assert!(fresh);
        (c, path)
    }
    #[test]
    fn a_new_card_is_fat32_and_comes_up_as_idf_asks() {
        let (mut c, path) = card("init");
        assert_eq!(c.sectors, 64 * 2048);
        assert_eq!(c.command(52, 0, 0).0, None, "not an SDIO card");
        assert_eq!(c.command(8, 0x1aa, 0).0.unwrap()[0], 0x1aa);
        assert_eq!(c.command(41, 0, 0).0, None, "ACMD41 needs CMD55 before it");
        assert_ne!(c.command(55, 0, 0).0.unwrap()[0] & (1 << 5), 0, "APP_CMD");
        assert_eq!(c.command(41, 0x40ff_8000, 0).0.unwrap()[0] >> 30, 3, "ready, SDHC");
        assert_eq!(c.command(2, 0, 0).0.unwrap()[3] >> 24, 0x54);
        let rca = c.command(3, 0, 0).0.unwrap()[0] >> 16;
        let csd = c.command(9, rca << 16, 0).0.unwrap();
        assert_eq!(csd[3] >> 30, 1, "CSD version 2.0");
        let c_size = ((csd[1] >> 16) | (csd[2] << 16)) & 0x3f_ffff;
        assert_eq!((c_size as u64 + 1) << 10, c.sectors, "the capacity IDF works out");
        assert_eq!((c.command(7, rca << 16, 0).0.unwrap()[0] >> 9) & 15, 3, "it was in stand-by when selected");
        assert_eq!((c.command(13, rca << 16, 0).0.unwrap()[0] >> 8) & 0x1f, 0b1001, "transfer state, ready for data");
        c.command(55, rca << 16, 0);
        assert_eq!(c.command(51, 0, 8).1, Phase::Read(vec![0, 5, 0, 0, 0, 0, 0, 0]));
        let (_, Phase::Read(boot)) = c.command(17, 0, 512) else { panic!() };
        assert_eq!((&boot[82..90], boot[510], boot[511]), (&b"FAT32   "[..], 0x55, 0xaa));
        let (_, Phase::Read(fat)) = c.command(17, 32, 512) else { panic!() };
        assert_eq!(&fat[..12], &[0xf8, 0xff, 0xff, 0x0f, 0xff, 0xff, 0xff, 0x0f, 0xff, 0xff, 0xff, 0x0f]);
        assert_eq!(c.command(25, 1000, 1024).1, Phase::Write { lba: 1000, bytes: 1024 });
        c.store(1000, &[7u8; 1024]);
        let (_, Phase::Read(back)) = c.command(18, 1001, 1024) else { panic!() };
        assert_eq!((&back[..512], &back[512..]), (&[7u8; 512][..], &[0u8; 512][..]));
        drop(c);
        let (again, fresh) = SdCard::open(&path, 64).unwrap();
        assert!(!fresh && again.sectors == 64 * 2048, "the file is the card: it stays");
        let _ = std::fs::remove_file(&path);
    }
}
