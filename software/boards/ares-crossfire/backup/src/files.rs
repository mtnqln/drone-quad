//! Saved files: never overwritten, checked after writing.
use crate::{msp, rom, rom::Chip, sha256, stop, Error, Link};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

/// Our images carry this text, see `boards/ares-crossfire/src/report.rs`.
pub const OURS: &[u8] = b"DRONEQUAD:";

fn file(folder: &Path, name: &str, end: &str) -> Result<PathBuf, Error> {
    let good = |c: char| c.is_ascii_alphanumeric() || c == '-' || c == '_';
    if name.is_empty() || name.len() > 60 || !name.chars().all(good) {
        return stop("The name can only use letters, digits, '-' and '_'.");
    }
    let path = folder.join(format!("{name}{end}"));
    if path.symlink_metadata().is_ok() {
        return stop(format!(
            "{} already exists. It is never replaced: choose another name.",
            path.display()
        ));
    }
    Ok(path)
}

fn write_new(path: &Path, data: &[u8]) -> Result<(), Error> {
    let bad = |e: std::io::Error| Error::Stop(format!("Cannot write {}: {e}", path.display()));
    let mut out = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(bad)?;
    let done = out
        .write_all(data)
        .and_then(|()| out.sync_all())
        .and_then(|()| fs::read(path));
    match done {
        Ok(back) if back == data => Ok(()),
        other => {
            // Created just above, so this is our own incomplete file.
            let _ = fs::remove_file(path);
            other.map_err(bad)?;
            stop(format!(
                "{} was not written correctly. Check the disk.",
                path.display()
            ))
        }
    }
}

#[derive(Debug)]
pub struct Saved {
    pub path: PathBuf,
    pub chip: Chip,
    pub sha256: String,
}

/// In a git worktree `.git` is a file, and `git worktree remove` deletes ignored files without a question.
pub fn lasting(folder: &Path) -> Result<(), Error> {
    let git = folder.ancestors().map(|p| p.join(".git"));
    if git
        .into_iter()
        .find(|p| p.exists())
        .is_some_and(|p| p.is_file())
    {
        return stop("This is a temporary copy of the project, and a backup here could be deleted with it. Run this in the main project folder.");
    }
    Ok(())
}

pub fn save(
    link: &mut dyn Link,
    folder: &Path,
    name: &str,
    progress: &mut dyn FnMut(usize),
) -> Result<Saved, Error> {
    let path = file(folder, name, ".bin")?;
    let sum = file(folder, name, ".bin.sha256")?;
    fs::create_dir_all(folder)
        .map_err(|e| Error::Stop(format!("Cannot create {}: {e}", folder.display())))?;
    rom::start(link)?;
    let (chip, data) = rom::copy(link, progress)?;
    if !rom::looks_like_firmware(&data) {
        return stop("The flash is empty or holds no firmware. Nothing is saved.");
    }
    if name == "original" && data.windows(OURS.len()).any(|w| w == OURS) {
        return stop("The board holds our own program, not the original. Nothing is saved. Find your first backup, or give another name.");
    }
    let sha256 = sha256::hex(&data);
    write_new(&path, &data)?;
    // Written last: a .bin without it is incomplete.
    if let Err(e) = write_new(&sum, format!("{sha256}  {name}.bin\n").as_bytes()) {
        let _ = fs::remove_file(&path);
        return Err(e);
    }
    Ok(Saved { path, chip, sha256 })
}

pub fn save_settings(link: &mut dyn Link, folder: &Path, name: &str) -> Result<PathBuf, Error> {
    let path = file(folder, name, "-settings.txt")?;
    fs::create_dir_all(folder)
        .map_err(|e| Error::Stop(format!("Cannot create {}: {e}", folder.display())))?;
    let text = msp::settings(link)?;
    write_new(&path, text.as_bytes())?;
    Ok(path)
}

/// Reads a saved file and checks its SHA-256.
pub fn load(path: &Path) -> Result<Vec<u8>, Error> {
    let read = |p: &Path| {
        fs::read(p).map_err(|e| Error::Stop(format!("Cannot read {}: {e}", p.display())))
    };
    let data = read(path)?;
    let mut sum = path.as_os_str().to_owned();
    sum.push(".sha256");
    let sum = read(Path::new(&sum))?;
    if data.is_empty() || sum.get(..64) != Some(sha256::hex(&data).as_bytes()) {
        return stop(format!(
            "{} is damaged: its SHA-256 is wrong. Do not use it.",
            path.display()
        ));
    }
    Ok(data)
}

#[derive(Debug, PartialEq, Eq)]
pub enum Check {
    Same,
    Different { bytes: usize, first: usize },
}

pub fn check(
    link: &mut dyn Link,
    path: &Path,
    progress: &mut dyn FnMut(usize),
) -> Result<Check, Error> {
    let saved = load(path)?;
    rom::start(link)?;
    let (_, board) = rom::copy(link, progress)?;
    if board.len() != saved.len() {
        return stop(format!(
            "The file has {} bytes, the board has {}.",
            saved.len(),
            board.len()
        ));
    }
    let mut wrong = (0..saved.len()).filter(|&i| saved[i] != board[i]);
    Ok(match wrong.next() {
        None => Check::Same,
        Some(first) => Check::Different {
            bytes: 1 + wrong.count(),
            first,
        },
    })
}
