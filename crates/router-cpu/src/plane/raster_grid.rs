const MAX_CELLS: usize = 1_048_576;

fn fits(w: i64, h: i64, pitch: i64) -> Option<(usize, usize)> {
    let width = usize::try_from((w - 1) / pitch + 1).ok()?;
    let height = usize::try_from((h - 1) / pitch + 1).ok()?;
    width
        .checked_mul(height)
        .filter(|&len| len <= MAX_CELLS)
        .map(|len| (width, len))
}

pub(crate) fn raster_pitch(p: &grid_core::PlaneIR) -> i64 {
    let (x, y, right, bottom) = p.bbox_nm;
    let (Some(w), Some(h)) = (right.checked_sub(x), bottom.checked_sub(y)) else {
        return 0;
    };
    let thickness = if p.min_thickness_nm > 0 {
        p.min_thickness_nm
    } else {
        150_000
    };
    choose_grid(w, h, thickness).map_or(0, |g| g.0)
}

pub(super) fn choose_grid(w: i64, h: i64, thickness: i64) -> Option<(i64, usize, usize, usize)> {
    if w <= 0 || h <= 0 || thickness <= 0 {
        return None;
    }
    let pitch_for = |k: i64| ((thickness - 1) / k + 1).max(25_000);
    let finish = |pitch: i64, (width, len): (usize, usize)| {
        Some((pitch, width, len, ((thickness - 1) / pitch + 1) as usize))
    };
    let k_max = ((thickness - 1) / 75_000 + 1).max(if thickness >= 75_000 { 3 } else { 2 });
    let p_max = pitch_for(k_max);
    if let Some(dim) = fits(w, h, p_max) {
        return finish(p_max, dim);
    }
    let p1 = pitch_for(1);
    if fits(w, h, p1).is_some() {
        let (mut lo, mut hi) = (1i64, k_max);
        while lo < hi {
            let mid = lo + (hi - lo + 1) / 2;
            if fits(w, h, pitch_for(mid)).is_some() {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        let pitch = pitch_for(lo);
        return fits(w, h, pitch).and_then(|dim| finish(pitch, dim));
    }
    let mut pitch = p1;
    loop {
        pitch = pitch.checked_mul(2)?;
        if let Some(dim) = fits(w, h, pitch) {
            return finish(pitch, dim);
        }
    }
}
