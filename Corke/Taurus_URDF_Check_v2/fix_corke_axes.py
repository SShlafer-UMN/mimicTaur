"""Create a kinematically equivalent URDF for Corke's cardinal-axis importer.

Original URDF and mesh files are never modified. Output stays beside input.
"""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


def numbers(text):
    return np.array([float(x) for x in text.split()])


def fmt(v):
    return ' '.join(format(float(x), '.17g') for x in v)


def origin(j):
    o = j.find('origin')
    T = np.eye(4)
    if o is not None:
        T[:3, :3] = Rotation.from_euler('xyz', numbers(o.get('rpy', '0 0 0'))).as_matrix()
        T[:3, 3] = numbers(o.get('xyz', '0 0 0'))
    return T


def set_origin(j, R, xyz):
    o = j.find('origin')
    if o is None:
        o = ET.Element('origin')
        j.insert(0, o)
    o.set('xyz', fmt(xyz))
    o.set('rpy', fmt(Rotation.from_matrix(R).as_euler('xyz')))


def axis(j):
    a = j.find('axis')
    v = numbers(a.get('xyz', '1 0 0')) if a is not None else np.array([1., 0., 0.])
    n = np.linalg.norm(v)
    if not np.isfinite(n) or n == 0:
        raise ValueError(f'Invalid axis in {j.get("name")}')
    return v / n


def align_z(a):
    # Build a proper orthonormal rotation C whose third column is a.
    seed = np.eye(3)[np.argmin(np.abs(a))]
    x = np.cross(seed, a)
    x /= np.linalg.norm(x)
    y = np.cross(a, x)
    return np.column_stack((x, y, a))


def fk(root, angles):
    joints = root.findall('joint')
    children = {j.find('child').get('link') for j in joints}
    roots = [l.get('name') for l in root.findall('link') if l.get('name') not in children]
    if len(roots) != 1:
        raise ValueError('Expected a single connected URDF tree')
    poses = {roots[0]: np.eye(4)}
    remaining = list(joints)
    while remaining:
        ready = [j for j in remaining if j.find('parent').get('link') in poses]
        if not ready:
            raise ValueError('Disconnected joint tree')
        for j in ready:
            T = origin(j)
            q = angles.get(j.get('name'), 0.)
            kind = j.get('type')
            M = np.eye(4)
            if kind in ('revolute', 'continuous'):
                M[:3, :3] = Rotation.from_rotvec(axis(j) * q).as_matrix()
            elif kind == 'prismatic':
                M[:3, 3] = axis(j) * q
            elif kind != 'fixed':
                raise ValueError(f'Unsupported joint type: {kind}')
            poses[j.find('child').get('link')] = poses[j.find('parent').get('link')] @ T @ M
            remaining.remove(j)
    return poses


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('urdf', type=Path)
    args = p.parse_args()
    source = args.urdf.resolve()
    output = source.with_name(source.stem + '_corke.urdf')
    original = ET.parse(source).getroot()
    root = ET.parse(source).getroot()
    used = {e.get('name') for e in root.findall('link') + root.findall('joint')}
    count = 0
    for j in list(root.findall('joint')):
        if j.get('type') not in ('revolute', 'continuous', 'prismatic'):
            continue
        a = axis(j)
        ae = j.find('axis')
        if ae is None:
            ae = ET.SubElement(j, 'axis')
        if np.count_nonzero(a) == 1:
            ae.set('xyz', fmt(a))
            continue
        name = j.get('name')
        child = j.find('child').get('link')
        dummy = name + '__axis_frame'
        fixed = name + '__restore_frame'
        if dummy in used or fixed in used:
            raise ValueError(f'Name collision: {name}')
        used.update((dummy, fixed))
        C = align_z(a)
        T = origin(j)
        set_origin(j, T[:3, :3] @ C, T[:3, 3])
        ae.set('xyz', '0 0 1')
        j.find('child').set('link', dummy)
        link = ET.SubElement(root, 'link', name=dummy)
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'origin', xyz='0 0 0', rpy='0 0 0')
        ET.SubElement(inertial, 'mass', value='0')
        ET.SubElement(inertial, 'inertia', **{k:'0' for k in ('ixx','ixy','ixz','iyy','iyz','izz')})
        f = ET.SubElement(root, 'joint', name=fixed, type='fixed')
        ET.SubElement(f, 'parent', link=dummy)
        ET.SubElement(f, 'child', link=child)
        ET.SubElement(f, 'axis', xyz='1 0 0')
        set_origin(f, C.T, np.zeros(3))
        print(f'Converted {name}: {fmt(a)} -> 0 0 1 (restored original child frame)')
        count += 1
    # Compare full homogeneous transforms of all original physical links.
    rng = np.random.default_rng(1)
    names = [j.get('name') for j in original.findall('joint') if j.get('type') != 'fixed']
    max_p, max_r = 0., 0.
    for k in range(101):
        q = {} if k == 0 else dict(zip(names, rng.uniform(-1, 1, len(names))))
        A, B = fk(original, q), fk(root, q)
        for n in A:
            max_p = max(max_p, np.linalg.norm(A[n][:3,3] - B[n][:3,3]))
            max_r = max(max_r, Rotation.from_matrix(A[n][:3,:3].T @ B[n][:3,:3]).magnitude())
    if max_p > 1e-9 or max_r > 1e-9:
        raise RuntimeError(f'Equivalence check failed: {max_p} m, {max_r} rad')
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(output, encoding='utf-8', xml_declaration=True)
    print(f'Converted {count} joints. Verified 101 configurations including zero.')
    print(f'Max position difference: {max_p:.3e} m')
    print(f'Max orientation difference: {max_r:.3e} rad')
    print(f'Saved: {output}')
    print('Original URDF unchanged.')

if __name__ == '__main__':
    main()
