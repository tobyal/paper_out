"""Compose collision evidence from saved Isaac frames and saved audit outputs.

No pose/model edits, training, planning, interpolation, or physics stepping.
All CAD-derived figures remain in the private result directory.
"""
import json
import shutil
import numpy as np
import matplotlib.pyplot as plt
from matplotlib import patheffects
from matplotlib.lines import Line2D
import final_paper_diagrams as old
import paper_final_v2 as v2
from paper_collision_common import ROOT, PUBLIC, PRIVATE, sha, write

REVISED = PRIVATE / 'revised_figures'
BOARDS = PRIVATE / 'multiview'
READ = lambda p: json.loads(p.read_text(encoding='utf-8'))


def save(fig, folder, name):
    folder.mkdir(parents=True, exist_ok=True)
    for ext in ['pdf', 'svg', 'png']:
        fig.savefig(folder / (name + '.' + ext), dpi=600)
    plt.close(fig)


def panel(ax, frame, directory, title, distance, overlay=False):
    old.image_panel(ax, frame, directory, title, overlay=overlay)
    label = 'Surface intersection' if distance == 0 else f'Source surface gap: {distance:.2f} mm'
    ax.text(.02, .025, label, transform=ax.transAxes, fontsize=7.2,
            color=old.RED if distance == 0 else old.INK,
            bbox=dict(fc='white', ec='none', alpha=.90, pad=1.5))


def board(keys, name, title, directories, lookup, selected):
    n = len(keys)
    fig, axes = plt.subplots(n, 3, figsize=(185/25.4, (n*48+34)/25.4))
    for row, key in enumerate(keys):
        for col, (label, directory) in enumerate(directories.items()):
            frame = lookup[label][key]
            row_title = f'{key.replace("_mesh_", " · mesh-")} · {frame["sample_index"]+1}/{frame["sample_count"]}'
            panel(axes[row, col], frame, directory,
                  f'{label}\n{row_title}', selected[key]['source_surface_distance_mm'])
            axes[row, col].title.set_fontsize(6.9)
    fig.text(.5, .985, title, ha='center', va='top', fontsize=10, weight='bold')
    fig.text(.025, .041, 'Same saved q across each row. Opaque geometry; only the camera changes.', fontsize=7.8)
    fig.text(.025, .019, 'Distances: original collision triangles. Gray body: visual LOD. Red: intersecting link 4.', fontsize=7.6)
    fig.subplots_adjust(left=.018, right=.982, top=.91, bottom=.075, hspace=.31, wspace=.035)
    save(fig, BOARDS, name)


def clearance_plot():
    fig, axes = plt.subplots(2, 2, figsize=(175/25.4, 115/25.4))
    choices = [('R12_W005_mesh_on', old.BLUE), ('R22_W024_mesh_on', old.GREEN),
               ('R11_W002_dense_on', old.BLUE), ('R22_W024_dense_on', old.GREEN)]
    for ax, (key, color) in zip(axes.ravel(), choices):
        with np.load(PRIVATE/'fcl'/(key+'.npz')) as d:
            distance = d['source_surface_distance_m'].min(axis=1)*1000
        x = np.arange(1, len(distance)+1)
        i = int(np.argmin(distance))
        ax.plot(x, distance, color=color, lw=1.1)
        ax.plot(x[i], distance[i], 'o', ms=3, color=color, clip_on=False)
        ax.set_title(key.replace('_mesh_on', ' · mesh-on').replace('_dense_on', ' · dense mesh-on'), loc='left', fontsize=8.3)
        ax.text(.98, .93, f'min = {distance[i]:.2f} mm', transform=ax.transAxes, ha='right', va='top', fontsize=8)
        ax.set(xlim=(1, len(x)), ylim=(0, float(distance.max())*1.23), xlabel='Saved node index', ylabel='Surface distance (mm)')
        ax.tick_params(labelsize=7.5); ax.grid(alpha=.16)
    fig.text(.5, .985, 'Source-mesh clearance at saved mesh-on nodes', ha='center', va='top', fontsize=10, weight='bold')
    fig.text(.5, .023, 'Minimum over 7 link meshes × 3 vehicle parts; discrete nodes, unsigned surface distance.', ha='center', fontsize=7.7)
    fig.subplots_adjust(left=.11, right=.98, bottom=.14, top=.86, hspace=.58, wspace=.36)
    save(fig, PUBLIC, 'C4_saved_node_surface_clearance')


def main():
    original = ROOT/'results/paper_final_v2_private/reused_nodes'
    directories = {'Original view': original, 'Opposite view': PRIVATE/'views_opposite', 'Top view': PRIVATE/'views_top'}
    manifests = {label: READ(d/'render_manifest.json') for label, d in directories.items()}
    lookup = {label: {f['key']: f for f in m['frames']} for label, m in manifests.items()}
    summary = READ(PUBLIC/'audit_summary.json')
    selected = {r['configuration']: r for r in summary['published_configuration_summary']}
    assert len(selected) == 10
    for label, manifest in manifests.items():
        assert manifest['status'] == 'PASSED'
        for key in selected:
            frame = lookup[label][key]; base = lookup['Original view'][key]
            for field in ['q_sha256', 'source_npz_sha256', 'sample_index', 'source_scene_sha256']:
                assert frame[field] == base[field], (label, key, field)
            assert sha(directories[label]/frame['image']) == frame['image_sha256']
        if label != 'Original view':
            for scene in manifest['scenes']:
                assert scene['mesh_arrays_before'] == scene['mesh_arrays_after']
                assert scene['source_file_unchanged']
    board(['R12_W005_mesh_off', 'R12_W005_mesh_on', 'R22_W024_mesh_off', 'R22_W024_mesh_on'],
          'C1_E4_mesh_off_on_multiview', 'E4-2: intentional intersections and mesh-on configurations', directories, lookup, selected)
    board(['R11_W002_'+phase for phase in ['start', 'middle', 'end']],
          'C2_M1_E5_R11_multiview', 'M1(c) / E5-1: R11_W002 saved configurations', directories, lookup, selected)
    board(['R22_W024_'+phase for phase in ['start', 'middle', 'end']],
          'C3_E5_R22_multiview', 'E5-1: R22_W024 saved configurations', directories, lookup, selected)
    clearance_plot()

    # M1(a,b) reuse the exact common-C assigned-path panels. Only (c) changes view.
    stage = PRIVATE/'selected_frames'; stage.mkdir(parents=True, exist_ok=True)
    frame = lookup['Opposite view']['R11_W002_middle']
    shutil.copy2(directories['Opposite view']/frame['image'], stage/frame['image'])
    write(stage/'render_manifest.json', dict(status='PASSED', frames=[frame]))
    REVISED.mkdir(parents=True, exist_ok=True)
    # Reuse the assigned-path panel code; read the new camera explicitly for (c).
    curves, _ = v2.load_assigned_references()
    scene = ROOT/'results/paper_final_v2_private/scene_b'
    m = READ(scene/'render_manifest.json'); body_frames = {f['key']: f for f in m['frames']}
    fig = plt.figure(figsize=(175/25.4, 165/25.4))
    handles = [Line2D([0], [0], color=v2.ROBOT_COLORS[r], ls=v2.ROBOT_STYLES[r], lw=1.5,
                     label=f'{r}: {v2.EXPECTED[r]} paths') for r in v2.EXPECTED]
    fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(.5, .995), ncol=4,
               frameon=False, fontsize=8.1, columnspacing=1.2, handlelength=2.4)
    ax = fig.add_axes([.025, .435, .95, .485])
    v2.assigned_panel(ax, body_frames['oblique'], scene, curves, '(a) Existing assignment: 162 reference paths in one nominal body scene')
    ax = fig.add_axes([.025, .105, .455, .275])
    v2.assigned_panel(ax, body_frames['top'], scene, curves, '(b) Top view of the same assigned paths')
    ax = fig.add_axes([.52, .105, .455, .275])
    panel(ax, frame, stage, '(c) R11_W002 · one 1P + 6R robot', selected[frame['key']]['source_surface_distance_mm'])
    data = old.read_npz(ROOT/frame['source_npz'])
    xy = v2.projection(old.ref_tcp(data)[:, :3], frame)
    line, = ax.plot(*xy.T, color=v2.ROBOT_COLORS['R11'], lw=1.45, zorder=6)
    line.set_path_effects([patheffects.Stroke(linewidth=2.7, foreground='white'), patheffects.Normal()])
    ax.plot(*xy[frame['sample_index']], marker='o', ms=3.1, mfc=v2.ROBOT_COLORS['R11'], mec='white', mew=.6, zorder=7)
    fig.text(.025, .064, 'Given allocation; independent planning. Panel (c): saved node 210/418.', fontsize=8.3)
    fig.text(.025, .030, 'TCP curves are projection annotations; they are not physical tool geometry.', fontsize=8.0, color=old.GRAY)
    save(fig, REVISED, 'M1_station_single_robot_path')

    # Retain the E4 original paired camera so the true collision stays visible.
    fig, axes = plt.subplots(2, 2, figsize=(175/25.4, 124/25.4))
    for row, (task, n, generation) in enumerate([('R12_W005', 174, 'V3'), ('R22_W024', 131, 'V4.1')]):
        for col, variant in enumerate(['mesh_off', 'mesh_on']):
            key = task+'_'+variant; f = lookup['Original view'][key]
            mode = 'Gen. post-check (mesh-off)' if col == 0 else 'Gen. mesh-on'
            title = f'({chr(97+row*2+col)}) {task} ({generation})\n{mode} · intersections: {n if col == 0 else 0}/{n}'
            panel(axes[row, col], f, original, title, selected[key]['source_surface_distance_mm'])
    fig.text(.02, .041, 'Red: intersecting link 4. Displayed nodes: R12 88/174; R22 66/131.', fontsize=7.9)
    fig.text(.02, .018, 'Counts refer to saved path nodes; distances refer to the displayed configuration.', fontsize=7.7)
    fig.subplots_adjust(left=.015, right=.985, bottom=.085, top=.91, wspace=.035, hspace=.23)
    save(fig, REVISED, 'E4_02_mesh_configuration_cases')

    fig, axes = plt.subplots(2, 3, figsize=(175/25.4, 101/25.4))
    for row, task in enumerate(['R11_W002', 'R22_W024']):
        for col, phase in enumerate(['start', 'middle', 'end']):
            key = task+'_'+phase; f = lookup['Opposite view'][key]
            panel(axes[row, col], f, directories['Opposite view'],
                  f'({chr(97+row*3+col)}) {task}\nDense node {f["sample_index"]+1}/{f["sample_count"]}',
                  selected[key]['source_surface_distance_mm'])
    fig.text(.02, .043, 'Saved mesh-on commands; fixed opposite view per task. Geometry and q are unchanged.', fontsize=7.6)
    fig.text(.02, .019, 'Car: visual LOD. Gaps: source triangles. Gray TCP-offset guide is not a tool mesh.', fontsize=7.6)
    fig.subplots_adjust(left=.01, right=.99, bottom=.105, top=.91, wspace=.035, hspace=.26)
    save(fig, REVISED, 'E5_01_isaac_motion')
    write(PUBLIC/'figure_verification.json', dict(status='PASSED', script_sha256=sha(__file__),
        source_manifests={str(d.relative_to(ROOT)): sha(d/'render_manifest.json') for d in directories.values()},
        new_views=20, same_saved_q_verified=True, source_mesh_arrays_unchanged=True,
        modified_paper_figures=['M1', 'E4-2', 'E5-1'], other_paper_figures_modified=False,
        private_multiview_panels=30, scope='Camera and annotations only; no moved or hidden robot/car meshes.',
        files={str(f.relative_to(ROOT)): sha(f) for folder in [REVISED, BOARDS] for f in folder.iterdir() if f.suffix in ['.pdf', '.svg', '.png']}))
    print('PASSED: 30 multiview panels, 3 revised paper figures, saved-node clearance chart')


if __name__ == '__main__':
    main()
