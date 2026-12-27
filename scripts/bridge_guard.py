"""Validate the saved KiCad board after a two-net bridge repair."""
from collections import Counter
from dataclasses import dataclass

from bridge_escape import apply_bypass
from kicad_board_io import extract_fixed_copper
from pad_connectivity import Components, joined_main, pad_components, preserves_components, refill


@dataclass
class BridgeState:
    net: str
    signal_net: str
    target_uid: str
    before: Components
    protected: Counter


def _components(board):
    nets = {pad.GetNetname() for fp in board.GetFootprints() for pad in fp.Pads()
            if pad.GetNetCode() > 0}
    return pad_components(board, nets)


def _protected(api, board, editable):
    tracks, vias = extract_fixed_copper(api, board, "keep")
    return Counter(tuple(sorted(item.items())) for items in (tracks, vias) for item in items
                   if item["locked"] or item["net_name"] not in editable)


def _pad(board, name):
    matches = [pad for fp in board.GetFootprints() for pad in fp.Pads()
               if fp.GetReference() + "." + pad.GetNumber() == name]
    if len(matches) != 1:
        raise ValueError(f"Expected one pad named {name}")
    return matches[0]


def prepare(api, board, target, signal):
    """Edit a disposable board only. Discard it on any failed check."""
    pad, blocker = _pad(board, target), _pad(board, signal)
    net, other = pad.GetNetname(), blocker.GetNetname()
    if not net or not other or net == other:
        raise ValueError("Expected distinct assigned bridge nets")
    uid = pad.m_Uuid.AsString()
    before = _components(board)
    if frozenset([uid]) not in before.get(net, set()):
        raise ValueError("Expected an isolated target pad")
    state = BridgeState(net, other, uid, before, _protected(api, board, {net, other}))
    apply_bypass(api, board, pad, blocker)
    refill(api, board)
    return state


def verify(api, saved_board, state):
    """Compare the round-tripped board, including pad groups on untouched nets."""
    net, other = state.net, state.signal_net
    if _protected(api, saved_board, {net, other}) != state.protected:
        raise ValueError("Protected copper changed")
    new = _components(saved_board)
    if not preserves_components(state.before, new):
        raise ValueError("Pad lost, reassigned or disconnected")
    if not joined_main(state.before[net], new[net], state.target_uid):
        raise ValueError("Target failed to join the main component")
    if len(new[other]) != 1 or len(next(iter(new[other]))) < 2:
        raise ValueError("Bridge signal is not fully connected")
    return dict(net=net, signal_net=other, checked_nets=len(new), target_joined=True)
