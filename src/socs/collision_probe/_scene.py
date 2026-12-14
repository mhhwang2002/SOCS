from itertools import chain, combinations, product


def scene_pairs(scene):
    links = [link for robot in scene["robots"] for link in robot["links"]]
    obstacles = list(scene["obstacles"])
    ids = [item["id"] for item in links + obstacles]
    if len(set(ids)) != len(ids):
        raise ValueError("Collision item IDs must be unique.")
    known_ids = set(ids)
    excluded = set()
    for first, second in scene.get("excluded_pairs", ()):
        if first == second or first not in known_ids or second not in known_ids:
            raise ValueError(f"Invalid excluded collision pair: {(first, second)!r}")
        excluded.add(tuple(sorted((first, second))))
    candidates = (
        tuple(sorted((a["id"], b["id"])))
        for a, b in chain(combinations(links, 2), product(links, obstacles))
        if a.get("parent") != b["id"] and b.get("parent") != a["id"]
    )
    return links, obstacles, sorted(pair for pair in candidates if pair not in excluded)


def check_modes(accuracy_mode, stop_mode):
    if accuracy_mode not in ("leaf_bounding_volumes", "triangles"):
        raise ValueError(f"Unknown collision accuracy mode: {accuracy_mode!r}")
    if stop_mode not in ("first_detection", "all_detection"):
        raise ValueError(f"Unknown collision stop mode: {stop_mode!r}")


def check_transforms(transforms, link_ids):
    if transforms.keys() != link_ids:
        missing = sorted(link_ids - transforms.keys())
        extra = sorted(transforms.keys() - link_ids)
        raise ValueError(f"Expected exactly the robot link transforms. Missing: {missing}; extra: {extra}")
