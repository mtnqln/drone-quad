use crate::wire::{self, Cable, PAGE, SIZE};
use backup::{files, frame::FLASH, rom, sha256, stop, Error};
use std::{
    fs::{self, File, OpenOptions},
    io::Write,
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
};

const PREFIX: &[u8] = files::OURS;

fn checked(path: &Path, original: bool) -> Result<Vec<u8>, Error> {
    let max = if original { SIZE } else { 64 * PAGE };
    let size = fs::metadata(path)
        .map_err(|_| {
            Error::Stop(format!(
                "Cannot find {}. Check the file name.",
                path.display()
            ))
        })?
        .len();
    if size < 8 || size > max as u64 || (original && size != SIZE as u64) {
        return stop(
            "Wrong file size. Use a complete 128 KiB backup and a raw image of at most 64 KiB.",
        );
    }
    let data = files::load(path).map_err(|e| {
        Error::Stop(format!(
            "{e} Find the matching binary and its .sha256 file."
        ))
    })?;
    if data.len() as u64 != size || !rom::looks_like_firmware(&data) {
        return stop(
            "Missing or invalid start of firmware. Check the backup and rebuild the raw image.",
        );
    }
    let sp = u32::from_le_bytes(data[..4].try_into().unwrap());
    let reset = u32::from_le_bytes(data[4..8].try_into().unwrap()) & !1;
    if sp > 0x2000_5000
        || sp % 4 != 0
        || reset < FLASH + 8
        || (reset - FLASH) as usize + 2 > data.len()
    {
        return stop(
            "Stack or reset address is outside the expected memory. Check the board and files.",
        );
    }
    Ok(data)
}

fn marker(data: &[u8]) -> Result<bool, Error> {
    let mut hits = data
        .windows(PREFIX.len())
        .enumerate()
        .filter(|(_, w)| *w == PREFIX);
    if let (Some((i, _)), None) = (hits.next(), hits.next()) {
        for (text, motors) in [
            ("ares-crossfire:no-motors\0", false),
            ("ares-crossfire:motors\0", true),
        ] {
            if data[i + PREFIX.len()..].starts_with(text.as_bytes()) {
                return Ok(motors);
            }
        }
    }
    stop("Expected exactly one Crossfire marker. Rebuild the image for this board.")
}

pub struct Job {
    path: PathBuf,
    input: PathBuf,
    original: Vec<u8>,
    image: Option<Vec<u8>>,
    pub action: &'static str,
}

impl Job {
    pub fn load(path: &Path, image: Option<&Path>, allow: bool) -> Result<Self, Error> {
        let original = checked(path, true)?;
        if original.windows(PREFIX.len()).any(|w| w == PREFIX) {
            return stop("This backup looks like our own image. Find the original stock backup.");
        }
        let input = image.unwrap_or(path).to_owned();
        let image = image.map(|p| checked(p, false)).transpose()?;
        let action =
            match &image {
                None => "RESTORE ORIGINAL",
                Some(bytes) if !marker(bytes)? => "WRITE NO MOTORS",
                Some(_) if allow => "WRITE MOTORS",
                _ => return stop(
                    "This image can drive motors. Use the no-motors build or add --allow-motors.",
                ),
            };
        Ok(Self {
            path: path.to_owned(),
            input,
            original,
            image,
            action,
        })
    }

    pub fn run(
        &self,
        cable: &mut dyn Cable,
        confirm: impl FnOnce(&str) -> Result<bool, Error>,
    ) -> Result<(), Error> {
        rom::start(cable)?;
        let id = wire::identify(cable)?;
        let before = wire::read_all(cable)?;
        let mut name = self.path.as_os_str().to_owned();
        name.push(".recovery");
        let path = Path::new(&name);
        let proof = id.record(&self.original);
        let active = path.try_exists().map_err(disk)?;
        if active {
            check_record(path, &proof)?;
        } else if before != self.original {
            if rom::looks_like_firmware(&before)
                && !before.windows(PREFIX.len()).any(|w| w == PREFIX)
            {
                let mut bad = (0..SIZE).filter(|&i| before[i] != self.original[i]);
                let first = bad.next().unwrap_or(0) / PAGE;
                return stop(format!(
                    "The board is not exactly this backup: {} bytes differ, the first in page {first} (the settings are in the last pages, up to 127). \
                     Nothing was changed. The original firmware can save a setting by itself. In BOOT mode, run 'backup save PORT second', \
                     then use second.bin. Keep the old backup too.",
                    bad.count() + 1
                ));
            }
            return stop("Board differs from the backup and there is no recovery file. Find this board's original folder. Never replace the backup.");
        }
        // Everything outside the image is the original, even after damage by an earlier run.
        let mut target = self.original.clone();
        if let Some(bytes) = &self.image {
            target[..bytes.len()].copy_from_slice(bytes);
            target[bytes.len()..bytes.len().next_multiple_of(PAGE)].fill(255);
        }
        let pages: Vec<_> = before
            .as_chunks::<PAGE>()
            .0
            .iter()
            .zip(target.as_chunks::<PAGE>().0)
            .enumerate()
            .filter_map(|(i, (a, b))| (a != b).then_some(i))
            .collect();
        let source = if active {
            "Recovery file matches this chip and backup."
        } else {
            "All 128 KiB match the original backup."
        };
        let data = self.image.as_ref().unwrap_or(&self.original);
        let plan = format!(
            "{} on chip {:02x?}\n{source}\nBackup {:?}\nBackup SHA-256 {}\n\
             Input {:?} ({} bytes)\nInput SHA-256 {}\n\
             Erase and rewrite these 1 KiB pages (numbered from zero) {pages:?}. Verify all 128 KiB.",
            self.action, id.uid, self.path, sha256::hex(&self.original),
            self.input, data.len(), sha256::hex(data)
        );
        if !confirm(&plan)? {
            return stop("Cancelled. No changes were made.");
        }

        if wire::read_all(cable)? != before || wire::identify(cable)? != id {
            return stop("The board or its contents changed. Check the cable and start again.");
        }
        if checked(&self.path, true)? != self.original {
            return stop("The backup changed. Stop and check the second copy.");
        }
        if !active && !pages.is_empty() {
            let mut out = OpenOptions::new()
                .create_new(true)
                .write(true)
                .mode(0o600)
                .open(path)
                .map_err(disk)?;
            out.write_all(&proof)
                .and_then(|_| out.sync_all())
                .map_err(disk)?;
        } else if active {
            File::open(path).and_then(|f| f.sync_all()).map_err(disk)?;
        }
        if active || !pages.is_empty() {
            check_record(path, &proof)?;
            sync_parent(path)?;
        }
        if !pages.is_empty() {
            wire::program(cable, &target, &pages)?;
            if wire::read_all(cable)? != target || wire::identify(cable)? != id {
                return stop("Final check failed. Keep the backup and recovery file. Do not start the board.");
            }
        }
        if self.image.is_none() && active {
            check_record(path, &proof)?;
            fs::remove_file(path).map_err(disk)?;
            sync_parent(path)?;
        }
        Ok(())
    }
}

fn disk(e: std::io::Error) -> Error {
    Error::Stop(format!(
        "Cannot secure the recovery file ({e}). Check the backup folder and free space."
    ))
}
fn sync_parent(path: &Path) -> Result<(), Error> {
    File::open(
        path.parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new(".")),
    )
    .and_then(|f| f.sync_all())
    .map_err(disk)
}
fn check_record(path: &Path, expected: &[u8]) -> Result<(), Error> {
    if fs::read(path).map_err(disk)? != expected {
        return stop("The recovery file does not match the chip and original backup. Stop and find the correct folder.");
    }
    Ok(())
}
