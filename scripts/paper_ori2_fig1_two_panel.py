"""Compose the two-panel Figure 1 from frozen nominal geometry and reference paths."""
import argparse
import json
from pathlib import Path

import numpy as np
from matplotlib import patheffects

from paper_ori2_figures import (
    INK, OLD, PRIVATE, SCENE, SerialRobot, arrow, capture, data, dimensions,
    frozen, projection, sha,
)


def compose():
    fig = capture(frozen, 'save', frozen.scene)
    fig.set_size_inches(*dimensions(86))
    robot_ax, car_ax, top_ax = fig.axes
    top_ax.remove()
    for note in list(fig.texts):
        note.remove()
    # Crop each frozen view around the subject. The view and projection of all
    # paths stay fixed as the artists are positioned on the new page.
    car_ax.set_position([.016, .040, .565, .791])
    car_ax.set(xlim=(340,1860), ylim=(1085,15), title='')
    car_ax.set_title('',loc='left')
    robot_ax.set_position([.598, .040, .386, .791])
    robot_ax.set(xlim=(298,1502), ylim=(1200,0), title='')
    robot_ax.set_title('',loc='left')
    fig.text(.018,.858,'(a) Industrial car body and 162 TCP reference paths',fontsize=8.5)
    fig.text(.599,.858,'(b) Seven-DoF industrial robot',fontsize=8.5)
    assert len(car_ax.lines)==162
    for path in car_ax.lines:
        path.set_linewidth(1.03)
        path.set_path_effects([patheffects.withStroke(linewidth=1.55,foreground='white',alpha=.83)])
    fig.legends[0].set_bbox_to_anchor((.504,.993))
    fig.legends[0].set_in_layout(False)

    frames = frozen.frames(OLD/'reused_frames/original')
    frame = frames['R11_W002_kinematics']
    saved = data(frame['source_npz'])
    robot = SerialRobot(frozen.source('assets/assumption_robot/robot.urdf'))
    flange = robot.transforms(saved['q'][frame['sample_index']])[0]['flange']
    tcp = flange @ saved['T_F_TCP']
    offset_m = float(np.linalg.norm(tcp[:3,3] - flange[:3,3]))
    assert np.isclose(offset_m,.59)
    endpoints = projection([flange[:3,3],tcp[:3,3]],frame)
    dimension = endpoints + [-108,16]
    for endpoint,witness in zip(endpoints,dimension):
        robot_ax.plot(*np.vstack([endpoint,witness]).T,ls=':',color=INK,lw=.65,zorder=8)
    arrow(robot_ax,dimension[0],dimension[1],INK,style='<->',mutation_scale=8)
    for label in robot_ax.texts:
        label.set_fontsize(7.3)
        if label.get_text()=='J6':
            label.set_position((.08,.36))
        if label.get_text().startswith('J0:'):
            label.set_position((10,-7))
    robot_ax.annotate('590 mm nominal\ntool offset',dimension.mean(0),xytext=(.025,.145),
                      textcoords='axes fraction',ha='left',va='center',fontsize=7.0,
                      arrowprops=dict(arrowstyle='-',color=INK,lw=.55),zorder=9,
                      bbox=dict(fc='white',ec='none',alpha=.94,pad=1.05))
    assert len(fig.axes)==2
    return fig, offset_m


def main(output):
    output.mkdir(parents=True,exist_ok=True)
    fig, offset = compose()
    stem = 'Fig01_industrial_scene_robot'
    artifacts = {}
    for extension in ['pdf','svg','png']:
        path = output/f'{stem}.{extension}'
        fig.savefig(path,dpi=600)
        artifacts[path.name] = sha(path)
    evidence = dict(size_mm=[175,86],panel_count=2,paths_by_robot=frozen.v2.EXPECTED,
                    nominal_offset_mm=round(offset*1000,9),script_sha256=sha(__file__),
                    sources=frozen.SOURCES,files=artifacts)
    (output/'fig01_two_panel_manifest.json').write_text(
        json.dumps(evidence,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=PRIVATE/'fig01_two_panel')
    main(parser.parse_args().output)
