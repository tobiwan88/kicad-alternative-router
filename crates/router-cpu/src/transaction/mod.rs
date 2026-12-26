use crate::types::CommittedTask;

#[derive(Debug, Clone, Default)]
pub(crate) struct CopperState {
    pub(crate) committed: Vec<Option<CommittedTask>>,
    pub(crate) seg_to_task: Vec<usize>,
    pub(crate) via_owners: Vec<Vec<usize>>,
}
