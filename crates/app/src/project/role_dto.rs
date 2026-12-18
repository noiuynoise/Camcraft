//! The cached per-move roles (`crate::cl::RoleSpan`) in the project
//! file. Our own format; the additive law of the comps key: absent is
//! none - every untagged path, and every cache before the record.

use serde::{Deserialize, Serialize};

use crate::cl::{MoveRole, RoleSpan};

/// One cached role span: inclusive move indices and the role's tag.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct RoleSpanDto {
    pub first: u64,
    pub last: u64,
    pub role: String,
}

fn tag(r: MoveRole) -> &'static str {
    match r {
        MoveRole::Cut => "cut",
        MoveRole::Lead => "lead",
        MoveRole::FloorLink => "floor_link",
        MoveRole::AwayLink => "away_link",
        MoveRole::Descent { in_air: false } => "descent",
        MoveRole::Descent { in_air: true } => "descent_air",
    }
}

fn untag(s: &str) -> Option<MoveRole> {
    Some(match s {
        "cut" => MoveRole::Cut,
        "lead" => MoveRole::Lead,
        "floor_link" => MoveRole::FloorLink,
        "away_link" => MoveRole::AwayLink,
        "descent" => MoveRole::Descent { in_air: false },
        "descent_air" => MoveRole::Descent { in_air: true },
        _ => return None,
    })
}

impl RoleSpanDto {
    pub(super) fn from_span(r: &RoleSpan) -> Self {
        RoleSpanDto { first: r.first as u64, last: r.last as u64, role: tag(r.role).into() }
    }
}

/// The spans of a loaded path. A span that is unknown, out of range or
/// out of order is not trusted, and a path that loses any keeps none:
/// a wrong role is worse than none.
pub(super) fn load(dtos: &[RoleSpanDto], moves: usize) -> Vec<RoleSpan> {
    let spans: Option<Vec<RoleSpan>> = dtos
        .iter()
        .map(|d| {
            let (first, last) = (usize::try_from(d.first).ok()?, usize::try_from(d.last).ok()?);
            (first <= last && last < moves).then_some(())?;
            Some(RoleSpan { first, last, role: untag(&d.role)? })
        })
        .collect();
    match spans {
        Some(s) if s.windows(2).all(|w| w[0].last < w[1].first) => s,
        _ => Vec::new(),
    }
}
