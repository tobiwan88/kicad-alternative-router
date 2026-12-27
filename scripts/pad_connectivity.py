"""Compare KiCad pad connectivity independently of ratsnest representatives."""
from collections.abc import Iterable

Components = dict[str, set[frozenset[str]]]


def refill(api, board):
    board.BuildConnectivity()
    if len(board.Zones()):
        filler = api.ZONE_FILLER(board)
        if not filler.Fill(board.Zones()):
            raise ValueError("KiCad zone refill failed")
        board.BuildConnectivity()


def pad_components(board, nets: Iterable[str]) -> Components:
    """Refill a disposable board in memory and return pad UUID partitions by net."""
    import pcbnew

    pads = {net: {} for net in nets}
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            net = pad.GetNetname()
            if net in pads:
                uid = pad.m_Uuid.AsString()
                if not uid or uid in pads[net]:
                    raise ValueError(f"Invalid or duplicate pad UUID on {net}")
                pads[net][uid] = pad

    refill(api=pcbnew, board=board)
    connectivity = board.GetConnectivity()
    result = {}
    for net, members in pads.items():
        if not members:
            raise ValueError(f"No pads on {net}")
        groups = set()
        remaining = set(members)
        while remaining:
            uid = min(remaining)
            component = frozenset(
                item.m_Uuid.AsString()
                for item in connectivity.GetConnectedItems(members[uid])
                if item.Type() == pcbnew.PCB_PAD_T
            )
            if uid not in component or not component <= remaining:
                raise ValueError(f"Inconsistent pad connectivity on {net}")
            groups.add(component)
            remaining.difference_update(component)
        result[net] = groups
    return result


def preserves_components(before: Components, after: Components) -> bool:
    """Allow merges, while rejecting splits, pad loss and reassignment."""
    if not before or before.keys() != after.keys():
        return False
    for net, original in before.items():
        updated = after[net]
        if not original or not updated:
            return False
        for partition in (original, updated):
            if not all(partition) or sum(map(len, partition)) != len(set().union(*partition)):
                return False
        if set().union(*original) != set().union(*updated):
            return False
        if not all(any(group <= candidate for candidate in updated) for group in original):
            return False
    return True


def joined_main(old, new, uid):
    if frozenset([uid]) not in old:
        return False
    largest = max(map(len, old))
    main = [group for group in old if len(group) == largest]
    return (largest > 1 and len(main) == 1
            and any(uid in group and main[0] <= group for group in new))
