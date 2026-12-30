//! Private design updates from the SolidCraft desktop launcher.
//!
//! The pipe carries only a freshly generated sibling directory name.
//! There is no listener, arbitrary path, script or engine command here.
//! The regular geometry opener still owns validation, prompts and undo.
use eframe::egui;
use fieldcraft_ui_egui::ModelApp;
use std::{
    io::{BufRead, Read},
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver},
};

pub(crate) struct Pair {
    root: PathBuf,
    names: Receiver<String>,
    pending: Option<String>,
    current: Option<(u64, String)>,
}

fn valid(name: &str) -> bool {
    name.strip_prefix("study-").is_some_and(|id| id.bytes().all(|b| b.is_ascii_digit()) && id.parse::<u128>().is_ok_and(|n| n.to_string() == id))
}

fn resolve(root: &Path, name: &str) -> Option<String> {
    if !valid(name) {
        return None;
    }
    let file = root.join(name).join("part.sc");
    (file.canonicalize().ok()? == file && file.is_file()).then(|| file.to_str().map(String::from))?
}

fn receive(mut src: impl BufRead, mut send: impl FnMut(String) -> bool) {
    loop {
        let mut line = String::new();
        if src.by_ref().take(64).read_line(&mut line).is_err() || !line.ends_with('\n') {
            return;
        }
        line.pop();
        if !valid(&line) || !send(line) {
            return;
        }
    }
}

impl Pair {
    pub(crate) fn new(first: &str, ctx: egui::Context) -> Option<Self> {
        let dir = Path::new(first).parent()?;
        let root = dir.parent()?.canonicalize().ok()?;
        let name = dir.file_name()?.to_str()?;
        if resolve(&root, name).as_deref() != Some(first) {
            return None;
        }
        let (tx, names) = mpsc::sync_channel(2);
        std::thread::Builder::new()
            .name("solidcraft-updates".to_owned())
            .spawn(move || {
                receive(std::io::stdin().lock(), |name| {
                    let sent = tx.send(name).is_ok();
                    ctx.request_repaint();
                    sent
                });
            })
            .ok()?;
        Some(Self { root, names, pending: Some(first.to_owned()), current: None })
    }

    pub(crate) fn poll(&mut self, app: &mut ModelApp) {
        if app.busy().is_some() || app.prompt.is_some() {
            return;
        }
        let path = app.session.sources.design.as_ref().map(|d| d.path());
        let revision = app.session.opened();
        if let Some(expected) = self.pending.take()
            && path == Some(expected.as_str())
        {
            self.current = Some((revision, expected));
        }
        let Ok(next) = self.names.try_recv() else { return };
        if !self.current.as_ref().is_some_and(|(id, prev)| *id == revision && path == Some(prev.as_str())) {
            app.set_status("The paired study changed. Send a new study from SolidCraft.", true);
            return;
        }
        let Some(next) = resolve(&self.root, &next) else {
            app.set_status("The incoming SolidCraft design is unavailable. The study is unchanged.", true);
            return;
        };
        if path != Some(next.as_str()) {
            app.open_path(&next);
            self.pending = Some(next);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_a_generated_study_name_can_reach_the_window() {
        let mut got = vec![];
        receive(b"study-1\nstudy-2\n".as_slice(), |s| {
            got.push(s);
            true
        });
        assert_eq!(got, ["study-1", "study-2"]);
        for name in [
            "",
            "study-",
            "study-01",
            "study--1",
            "study-0/part.sc",
            "study-1/../study-2",
            "/tmp/study-3",
            "study-9223372036854775807999999999999999999999",
            "geometry.open",
            "new.study",
        ] {
            receive(format!("{name}\nstudy-42\n").as_bytes(), |_| panic!("unexpected handoff"));
        }
        receive(b"study-42".as_slice(), |_| panic!("incomplete update"));
    }

    #[test]
    fn no_missing_or_redirected_design_is_opened() {
        let home = std::env::temp_dir().join(format!("fc-pair-{}", std::process::id()));
        std::fs::create_dir(&home).unwrap();
        let root = home.canonicalize().unwrap();
        let dir = root.join("study-12");
        std::fs::create_dir(&dir).unwrap();
        assert_eq!(resolve(&root, "study-12"), None);
        let file = dir.join("part.sc");
        std::fs::write(&file, b"design").unwrap();
        assert_eq!(resolve(&root, "study-12").as_deref(), file.to_str());
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(&dir, root.join("study-9")).unwrap();
            assert_eq!(resolve(&root, "study-9"), None);
            std::fs::remove_file(root.join("study-9")).unwrap();
        }
        std::fs::remove_file(file).unwrap();
        std::fs::remove_dir(dir).unwrap();
        std::fs::remove_dir(root).unwrap();
    }
}
