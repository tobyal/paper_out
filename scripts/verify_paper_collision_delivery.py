"""Verify frozen inputs, figure exports, and collision-audit delivery provenance."""
import json
import subprocess
from PIL import Image
import numpy as np
from paper_collision_common import ROOT, PUBLIC, PRIVATE, sha, write, selection


def main():
    read = lambda p: json.loads(p.read_text(encoding='utf-8'))
    summary = read(PUBLIC/'audit_summary.json')
    figures = read(PUBLIC/'figure_verification.json')
    fcl = read(PRIVATE/'fcl/audit.json')
    assert summary['status'] == 'PASSED_WITH_SCOPE_LIMITS' and figures['status'] == 'PASSED'
    checked = {}
    def check(path, expected):
        assert sha(ROOT/path) == expected, path
        checked[path] = expected
    for p, h in summary['evidence_hashes'].items(): check(p, h)
    for p, h in figures['files'].items(): check(p, h)
    check('scripts/paper_collision_common.py', fcl['common_script_sha256'])
    check('scripts/paper_collision_figures.py', figures['script_sha256'])
    check('scripts/paper_collision_report.py', summary['script_sha256'])
    check('assets/assumption_robot/robot.urdf', fcl['urdf_sha256'])
    for source in fcl['robot_sources'].values(): check(source['source'], source['sha256'])
    for source in fcl['vehicle_sources'].values():
        check(source['source'], source['source_sha256']); check(source['cache'], source['cache_sha256'])
        check(source['visual_lod']['source'], source['visual_lod']['source_sha256'])
    for p, h in read(ROOT/'results/paper_final_v2/figure_revision_verification.json')['source_hashes'].items(): check(p, h)
    paths, frames = selection()
    for p in fcl['paths']: check(p['source_npz'], p['source_npz_sha256'])
    for frame in frames: check(frame['source_scene'], frame['source_scene_sha256'])
    self_hits = 0
    for item in paths:
        with np.load(PRIVATE/'fcl'/(item['key']+'.npz')) as d: self_hits += int(d['self_intersections'].sum())
    assert self_hits == 0
    for view in ['views_opposite', 'views_top']:
        manifest = read(PRIVATE/view/'render_manifest.json')
        check('scripts/paper_collision_render.py', manifest['script_sha256'])
        assert len(manifest['frames']) == 10
    reviews = PRIVATE/'pdf_review'; reviews.mkdir(exist_ok=True)
    exports = []
    for folder in [PUBLIC, PRIVATE/'multiview', PRIVATE/'revised_figures']:
        for pdf in sorted(folder.glob('*.pdf')):
            info = subprocess.check_output(['pdfinfo', str(pdf)], text=True)
            assert 'Pages:           1' in info, info
            extracted = subprocess.check_output(['pdftotext', str(pdf), '-'], text=True)
            assert len(extracted.strip()) > 100
            with Image.open(pdf.with_suffix('.png')) as im:
                assert min(im.info.get('dpi', (0, 0))) > 599
                dimensions = list(im.size)
            assert '<svg' in pdf.with_suffix('.svg').read_text(encoding='utf-8')[:1000]
            subprocess.run(['pdftoppm', '-scale-to', '1800', '-singlefile', '-png', str(pdf), str(reviews/pdf.stem)], check=True, stdout=subprocess.DEVNULL)
            exports.append(dict(name=pdf.stem, png_pixels=dimensions, formats=['pdf', 'svg', 'png'], pages=1))
    assert len(exports) == 7
    write(PUBLIC/'delivery_verification.json', dict(status='PASSED', script_sha256=sha(__file__),
        checked_hash_count=len(checked), checked_hashes=checked, figure_groups=exports,
        all_600dpi_png=True, pdf_renders_directory=str(reviews.relative_to(ROOT)),
        self_surface_intersection_pair_hits=self_hits, new_training_runs=0, new_planning_runs=0,
        source_geometry_and_original_results_preserved=True,
        limits=summary['scope']))
    print('PASSED', len(checked), 'hash checks;', len(exports), 'PDF/SVG/PNG groups; PDF previews saved')


if __name__ == '__main__':
    main()
