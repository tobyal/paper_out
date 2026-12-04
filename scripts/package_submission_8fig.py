"""Publish the frozen figure/table set into the local five-chapter paper folder.

This is filesystem packaging only. It does not publish private files to Git.
"""
from pathlib import Path
from datetime import datetime
import hashlib
import json
import os
import re
import shutil

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/paper_submission_8fig'
PRIVATE=ROOT/'results/paper_submission_8fig_private'
PAPER=ROOT.parent/'paper/ori'

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text(encoding='utf-8-sig'))
def write(p,d):p.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def relative(p,base):return Path(os.path.relpath(p,base)).as_posix()

def main():
    freeze=read(OUT/'FREEZE_MANIFEST.json');assert freeze['status']=='FROZEN'
    record=read(PRIVATE/'figure_sources.json');caps=read(ROOT/'docs/paper_submission_8fig_captions.json')
    for item in freeze['artifacts']:assert sha(ROOT/item['path'])==item['sha256']
    for sub in ['figures','tables','supplementary','backups']: (PAPER/sub).mkdir(parents=True,exist_ok=True)
    existing=PAPER/'main.md';stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
    backup=None
    if existing.exists():
        backup=PAPER/'backups'/f'main.before_8fig_{stamp}.md';assert not backup.exists()
        shutil.copy2(existing,backup);assert sha(existing)==sha(backup)
    for stem in ['figure_mapping.md','figure_manifest.json']:
        prior=PAPER/'figures'/stem;historical=PAPER/'figures'/(Path(stem).stem+'_16fig'+Path(stem).suffix)
        if prior.exists() and not historical.exists():shutil.copy2(prior,historical)
    template=(PRIVATE/'manuscript.template.md').read_text(encoding='utf-8')
    for i in range(1,9):
        f=record['figures'][str(i)];base=PRIVATE if f['private'] else OUT
        for ext in ['pdf','svg','png']:
            source=base/(f['name']+'.'+ext);dest=PAPER/'figures'/source.name
            shutil.copy2(source,dest);assert sha(source)==sha(dest)
        caption=caps[str(i)]['caption']
        # Caption begins with its figure title, so avoid duplicating that title.
        template=template.replace('{{FIG%02d}}'%i,f'<a id="fig{i:02d}"></a>\n\n![图{i} {f["title"]}](figures/{f["name"]}.png)\n\n**图{i}** {caption}')
    for i in range(1,6):
        t=record['tables'][str(i)]
        for ext in ['md','csv']:shutil.copy2(OUT/(t['name']+'.'+ext),PAPER/'tables'/(t['name']+'.'+ext))
        template=template.replace('{{TABLE%02d}}'%i,f'<a id="table{i:02d}"></a>\n\n**表{i} {t["caption"]}**\n\n'+t['markdown'])
    assert '{{' not in template
    assert len(re.findall(r'^!\[',template,re.M))==8
    assert len(re.findall(r'^\*\*表[1-5] ',template,re.M))==5
    assert [int(x) for x in re.findall(r'^## (\d+) ',template,re.M)]==[1,2,3,4,5]
    existing.write_text(template,encoding='utf-8')

    for base,local in [(OUT,False),(PAPER,True)]:
        index=['# 8 张正文图：图号、中文图注与数据来源','',
               '状态：FROZEN，2026-12-04。五章结构，8 张正文图、5 张正文表。图表身份以 FREEZE_MANIFEST.json 为准；后续进入论文文字撰写，不自动更换数据或路径版本。', '',
               '| 图号 | 图名 | 所属节 | 原图 | 处理 | 格式 |','|---|---|---|---|---|---|']
        if freeze.get('combined_private_pdf_path'):
            index[4:4]=[f'[当前8图合订本（私有）]({relative(ROOT/freeze["combined_private_pdf_path"],base)})','']
        for i in range(1,9):
            f=record['figures'][str(i)];folder=PAPER/'figures' if local else (PRIVATE if f['private'] else OUT)
            formats=' · '.join(f'[{ext.upper()}]({relative(folder/(f["name"]+"."+ext),base)})' for ext in ['pdf','svg','png'])
            actions={'byte-identical reuse':'原样复用','annotation correction only':'仅修正标注','same step data and layout; annotation repositioned':'原曲线与版式，移动标注','recomposed':'复用素材合并/精简'}
            index.append(f'| 图{i} | {f["title"]} | {f["section"]} | {f["origin"]} | {actions[f["action"]]} | {formats} |')
        index += ['','图1、图7、图8含私有工业派生图；仅留在授权本机与服务器。所有 PNG 为 600 dpi 成品画布，CAD 原帧分辨率保持原样。','']
        for i in range(1,9):
            c=caps[str(i)];index += [f'## 图{i}：{record["figures"][str(i)]["title"]}','','**中文图注：** '+c['caption'],'','**数据及素材来源：**']
            for src in c['sources']:index.append(f'- [{src}]({relative(ROOT/src,base)})')
            index.append('')
        (base/'FIGURE_INDEX.md').write_text('\n'.join(index),encoding='utf-8')
        tables=['# 五张正文表与统计口径','',
                '复用保存 CSV，保留精确值；正文显示值只作注明的小数位舍入。五张表分别对应第2.1、4.2、4.3、4.4、4.5节。','']
        for i in range(1,6):
            t=record['tables'][str(i)];folder=PAPER/'tables' if local else OUT
            tables += [f'## 表{i} {t["caption"]}','',t['markdown'],'',f'[CSV 精确值]({relative(folder/(t["name"]+".csv"),base)}) · [独立 Markdown 表]({relative(folder/(t["name"]+".md"),base)})','',
                       '来源：'+'；'.join(f'[{src}]({relative(ROOT/src,base)})' for src in t['sources'])+'。','']
        tables += ['表2保留全部162条分母，共同成功时间限152条；表3为44次共同成功运行；表4的时间属于原网格配置，不含V4.2缓存重选和离线复核；表5为四条修正路径的238个加密命令状态。R12_W018的加密路径下界为104.585 mm，图6原节点路径下界为99.562 mm。','']
        (base/'TABLE_INDEX.md').write_text('\n'.join(tables),encoding='utf-8')

    old_order=['M1_station_single_robot_path','M2_seven_dof_frames','M3_planning_framework','E2_01_budget_success','E2_02_paired_runtime','E3_01_optimization_ablation','E3_02_W004_optimization_trace','E4_01_mesh_performance','E4_02_mesh_configuration_cases','E4_03_clearance_sensitivity','E4_04_clearance_configuration_cases','E5_01_isaac_motion','E5_02_isaac_errors','E5_03_tcp_paths_optional','E5_04_joint_path_optional','E5_04b_R22_joint_comparison_optional']
    old=read(ROOT/'results/paper_final_v3_private/figure_sources.json')
    for folder,filename in [(OUT,'SUPPLEMENTARY_INDEX.md'),(PAPER/'supplementary','README.md')]:
        contents=['# 完整历史图与补充证据','',
                  '以下16组源图完整保留，不再全部嵌入正文。优先作为补充的内容为E2-2、完整E3-2、E4-1/E4-2/E4-4、E5-2/3/4/4b。私有工业几何和路径图继续限于授权本机/服务器。','',
                  '| 原图序号 | 原图文件 | 格式 |','|---|---|---|']
        for i,stem in enumerate(old_order,1):
            private=old['figures'][stem]['private'];directory=ROOT/('results/paper_final_v3_private' if private else 'results/paper_final_v3')
            links=' · '.join(f'[{ext.upper()}]({relative(directory/(stem+"."+ext),folder)})' for ext in ['pdf','svg','png'])
            contents.append(f'| {i} | {stem}'+('（私有）' if private else '')+f' | {links} |')
        contents += ['',f'[历史中文图注与来源]({relative(ROOT/"results/paper_final_v3/FIGURE_INDEX.md",folder)})','']
        if backup and folder!=OUT:contents.append(f'[原正文备份]({relative(backup,folder)})')
        if folder!=OUT and (PAPER/'main_GPT.pdf').exists():contents.append(f'[原47页 main_GPT.pdf]({relative(PAPER/"main_GPT.pdf",folder)})（历史参考；不作为新版正文PDF）。')
        previous=PRIVATE/'history/fig07_intersection_20261204/Fig07_mesh_clearance_configuration.pdf'
        if previous.exists():
            contents += ['',f'[历史图7：R12_W005 intersection与R12_W002间距修正对照]({relative(previous,folder)})。本轮正文图7已改为R12_W002/R22_W024的间距约束构型重选，原相交实验数据和该旧图完整保留。']
        (folder/filename).write_text('\n'.join(contents)+'\n',encoding='utf-8')
    shutil.copy2(PAPER/'FIGURE_INDEX.md',PAPER/'figures/figure_mapping.md')
    # Rewrite copied mapping links relative to its nested location.
    mapping=(PAPER/'FIGURE_INDEX.md').read_text(encoding='utf-8')
    mapping=re.sub(r'\]\(([^)#]+)\)',lambda m:']('+relative((PAPER/m.group(1)).resolve(),PAPER/'figures')+')',mapping)
    (PAPER/'figures/figure_mapping.md').write_text(mapping,encoding='utf-8')
    shutil.copy2(OUT/'FREEZE_MANIFEST.json',PAPER/'figures/FREEZE_MANIFEST.json')
    write(PAPER/'figures/figure_manifest.json',dict(status='FROZEN',date='2026-12-04',figures=record['figures'],format_files=24,source_manifest='../../../industrial_cppflow/results/paper_submission_8fig/FREEZE_MANIFEST.json'))
    for p in [existing,PAPER/'FIGURE_INDEX.md',PAPER/'TABLE_INDEX.md',PAPER/'supplementary/README.md',PAPER/'figures/figure_mapping.md']:
        for target in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf-8')):
            if '://' in target or target.startswith('#'):continue
            assert (p.parent/target.split('#')[0]).resolve().is_file(),(p,target)
    receipt=dict(status='PASSED',date='2026-12-04',main_figures=8,main_tables=5,
        chapters=5,main_sha256=sha(existing),main_backup=None if backup is None else backup.relative_to(PAPER).as_posix(),
        format_files=24,supplementary_original_groups=16,source_freeze_sha256=sha(OUT/'FREEZE_MANIFEST.json'))
    write(PAPER/'PAPER_ASSET_FREEZE.json',receipt)
    print(json.dumps(receipt,ensure_ascii=False))

if __name__=='__main__':main()
