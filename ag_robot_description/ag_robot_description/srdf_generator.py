#!/usr/bin/env python3
"""
Parse a (xacro-evaluated) URDF and build dictionaries of joint/parent/child relationships
using xml.etree.ElementTree. Joints that are contained *within* any <ros2_control>
block are ignored (as requested).


Outputs:
- `joints` : { joint_name: { 'parent': parent_link, 'child': child_link, 'type': joint_type } }
- `link_children` : { parent_link: [child_link, ...] }
- `link_parents` : { child_link: [parent_link, ...] }
- `adjacency` : { link: set(neighbor_links) } # undirected graph of link connectivity


Utility functions are provided to compute k-step neighbors and to produce unique
link-pairs that could be used for SRDF "disable_collisions" entries later.


Example usage: run this script pointing at your URDF file. By default it will try
"/mnt/data/ag_robot.urdf" (the path you provided in the conversation).
"""

from collections import defaultdict, deque
import xml.etree.ElementTree as ET
import sys


def local_name(elem):
    """Return the tag name without namespace."""
    return elem.tag.split("}")[-1]


def build_parent_map(root):
    """Build a map child->parent for quick ancestry checks."""
    parent_map = {}
    for parent in root.iter():
        for child in list(parent):
            parent_map[child] = parent
    return parent_map


def element_has_ancestor_with_localname(elem, parent_map, name):
    """Return True if any ancestor of `elem` has localname `name`."""
    cur = elem
    while cur in parent_map:
        cur = parent_map[cur]
        if local_name(cur) == name:
            return True
    return False


def find_child_by_localname(elem, name):
    """Return the first direct child element of `elem` whose localname matches `name`, or None."""
    for c in list(elem):
        if local_name(c) == name:
            return c
    return None


def parse_urdf_relationships(urdf_string):
    root = ET.fromstring(urdf_string)
    # tree = ET.parse(urdf_path)
    # root = tree.getroot()

    parent_map = build_parent_map(root)

    # Collect joints to ignore: any <joint> element that has a ros2_control ancestor
    joints_to_ignore = set()
    all_joint_elems = []
    for elem in root.iter():
        if local_name(elem) == "joint":
            all_joint_elems.append(elem)
            if element_has_ancestor_with_localname(
                elem, parent_map, "ros2_control"
            ):
                # ignore joints *inside* ros2_control
                name = elem.attrib.get("name")
                if name:
                    joints_to_ignore.add(name)

    joints = {}
    link_children = defaultdict(list)
    link_parents = defaultdict(list)
    adjacency = defaultdict(set)

    for joint in all_joint_elems:
        jname = joint.attrib.get("name")
        if not jname:
            continue
        if jname in joints_to_ignore:
            # skip
            continue

        # find <parent link="..."/> and <child link="..."/>
        parent_elem = find_child_by_localname(joint, "parent")
        child_elem = find_child_by_localname(joint, "child")

        parent_link = None
        child_link = None
        if parent_elem is not None:
            parent_link = parent_elem.attrib.get("link")
        if child_elem is not None:
            child_link = child_elem.attrib.get("link")

        jtype = joint.attrib.get("type")

        joints[jname] = {
            "parent": parent_link,
            "child": child_link,
            "type": jtype,
        }

        if parent_link and child_link:
            link_children[parent_link].append(child_link)
            link_parents[child_link].append(parent_link)
            adjacency[parent_link].add(child_link)
            adjacency[child_link].add(parent_link)
        else:
            # handle joints missing parent/child gracefully
            if parent_link:
                adjacency.setdefault(parent_link, set())
            if child_link:
                adjacency.setdefault(child_link, set())

    return {
        "joints": dict(joints),
        "link_children": dict(link_children),
        "link_parents": dict(link_parents),
        "adjacency": {k: set(v) for k, v in adjacency.items()},
        "joints_ignored": sorted(list(joints_to_ignore)),
    }


def k_step_neighbors(adjacency, start_link, k):
    """Return a dict distance->set(links) for all links within k steps of start_link (excluding start_link).


    adjacency: dict link->set(neighbors)
    start_link: str
    k: int (>=1)
    """
    if start_link not in adjacency:
        return {}
    visited = {start_link: 0}
    q = deque([start_link])

    while q:
        cur = q.popleft()
        dist = visited[cur]
        if dist >= k:
            continue
        for nb in adjacency.get(cur, ()):  # neighbors
            if nb not in visited:
                visited[nb] = dist + 1
                q.append(nb)

    # build mapping dist->set(links), exclude start_link
    dist_map = defaultdict(set)
    for node, d in visited.items():
        if node == start_link:
            continue
        if d <= k:
            dist_map[d].add(node)
    return dict(dist_map)


def collision_disable_pairs(adjacency, max_distance=1, include_distance=None):
    """Return a set of unique link-pairs (a,b) where distance between links <= max_distance.


    - adjacency: undirected link graph
    - max_distance: int >=1; any two links with shortest-path distance <= max_distance will be
    included.
    - include_distance: if provided (list or set of ints), only pairs whose distance is in that
    set will be returned. If None, all distances <= max_distance are included.


    Pairs are returned as tuples with sorted link names to avoid duplicates: (min, max)
    """
    if max_distance < 1:
        raise ValueError("max_distance must be >= 1")

    pairs = set()
    # pairs = {}
    # i = 0
    # for each link do a BFS up to max_distance
    for link in adjacency.keys():
        visited = {link: 0}
        q = deque([link])
        while q:
            cur = q.popleft()
            dist = visited[cur]
            if dist >= max_distance:
                continue
            for nb in adjacency.get(cur, ()):  # neighbors
                if nb not in visited:
                    visited[nb] = dist + 1
                    q.append(nb)
        # collect pairs (link, other) where 1 <= dist <= max_distance
        for other, d in visited.items():

            if other == link:
                continue
            if d >= 1 and d <= max_distance:
                if include_distance is None or d in include_distance:
                    a, b = sorted((link, other))
                    pairs.add((a, b))
                    # pairs[f"collision{i}a"] = a
                    # pairs[f"collision{i}b"] = b
                    # i += 1
    return list(pairs)


def main(
    urdf_path="/home/luke/ag_robot_ws/src/ag-robot/ag_robot_description/urdf/tmp/ag_robot.urdf",
):
    data = parse_urdf_relationships(urdf_path)

    print("Parsed joints (excluding those inside any <ros2_control> block):")
    print(f" joints found: {len(data['joints'])}")
    print(
        f" joints ignored (inside ros2_control): {len(data['joints_ignored'])}"
    )
    print("")

    # show a short sample of joints
    for jname, info in list(data["joints"].items())[:20]:
        print(
            f" {jname}: parent={info['parent']} -> child={info['child']} (type={info['type']})"
        )

    print("\nLink children mapping (parent -> children):")
    for parent, children in data["link_children"].items():
        print(f" {parent} -> {children}")

    print("\nAdjacency (link graph) summary:")
    for link, nbs in data["adjacency"].items():
        print(f" {link}: {sorted(nbs)}")

    # Example: compute all link pairs up to distance 2
    pairs = collision_disable_pairs(data["adjacency"], max_distance=1)
    print(
        f"\nCollision-disable candidate pairs (distance <= 2): {len(pairs)} pairs"
    )
    # for a, b in sorted(list(pairs)):
    #     print(f" {a} -- {b}")
    import pprint as pp

    pp.pprint(pairs)


if __name__ == "__main__":
    main()
