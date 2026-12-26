const SUFFIXES: [(&str, &str); 5] = [
    ("_P", "_N"),
    ("_DP", "_DN"),
    ("_DP", "_DM"),
    ("D+", "D-"),
    ("+", "-"),
];

use super::NetId;

fn bare_signal(stem: &str) -> bool {
    let leaf = stem.rsplit('/').next().unwrap_or_default();
    leaf.len() >= 2
        && (leaf.ends_with(|c: char| c.is_ascii_digit())
            || [
                "CK", "CLK", "DQS", "DQ", "RX", "TX", "DATA", "LANE", "REF", "SYNC", "STB",
            ]
            .iter()
            .any(|tag| leaf.ends_with(tag)))
}

fn indexed_mate(name: &str) -> Option<(String, String)> {
    let (base, digits) = name.rsplit_once('_')?;
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    if let Some(prefix) = base.strip_suffix("D+") {
        return Some((
            format!("{prefix}D-_{digits}"),
            format!("{prefix}D_{digits}"),
        ));
    }
    let prefix = base.strip_suffix("_P")?;
    (!prefix.is_empty() && prefix != "/")
        .then(|| (format!("{prefix}_N_{digits}"), format!("{prefix}_{digits}")))
}

pub(super) fn pair_mate(
    name: &str,
    find: impl Fn(&str) -> Option<NetId>,
) -> Option<(String, NetId)> {
    if let Some((mate, stem)) = indexed_mate(name) {
        if let Some(id) = find(&mate) {
            return Some((stem, id));
        }
    }
    for (sp, sn) in SUFFIXES.into_iter().chain([("P", "N")]) {
        let Some(stem) = name.strip_suffix(sp) else {
            continue;
        };
        if stem.is_empty() || stem == "/" || (sp == "P" && !bare_signal(stem)) {
            continue;
        }
        if let Some(id) = find(&format!("{stem}{sn}")) {
            return Some((stem.into(), id));
        }
    }
    None
}
