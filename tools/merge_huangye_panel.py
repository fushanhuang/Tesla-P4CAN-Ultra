#!/usr/bin/env python3
# 将 huangye 定制重放到上游 zh-CN/dashboard_source.zh-CN.html（v17 起用于上游基线合并）。
import sys

old = sys.argv[1] if len(sys.argv) > 1 else (
    '../_versions/v17-upstream-3487-merge-20261225/pre-change-src/zh-CN/dashboard_source.zh-CN.html')
p = 'zh-CN/dashboard_source.zh-CN.html'
o = open(old, encoding='utf-8').read()
s = open(p, encoding='utf-8').read()


def cut(text, start, end):
    i = text.find(start)
    assert i >= 0, start
    j = text.find(end, i + len(start))
    assert j >= 0, end
    return text[i:j]


row = cut(o, '<div class="listrow clickable" data-panel="panelRearBelt"', '\n')
panel = cut(o, '<section class="panel" id="panelRearBelt">', '<section class="panel" id="panelAbout">')
js = cut(o, '// ── 后排安全带提醒屏蔽', '// ── Ultra Modules UI')

# 1) 品牌与仓库
assert s.count('Freedom404') == 6, s.count('Freedom404')
s = s.replace('Freedom404', 'huangye')
assert s.count('lipanlp') == 3, s.count('lipanlp')
s = s.replace('lipanlp (huangye)', 'huangye')
s = s.replace('https://github.com/lipanlp/Tesla-P4CAN-Ultra',
              'https://github.com/fushanhuang/Tesla-P4CAN-Ultra')
assert 'lipanlp' not in s

# 2) 关于页详情节点
needle = '<div id="aboutFirmwareVersion" style="font-size:28px;font-weight:750;margin-top:12px"></div>'
assert needle in s
s = s.replace(needle, needle +
              '<div id="aboutFirmwareDetail" style="font-size:12px;color:var(--muted);margin-top:8px;overflow-wrap:anywhere"></div>', 1)

# 3) OTA 页当前版本显示
i = s.find('<section class="panel" id="panelOta">')
assert i > 0
j = s.find('class="ota"', i)
assert j > 0
j = s.find('>', j) + 1
s = s[:j] + '\n<div id="otaCurrentVer" class="softNote" style="font-size:12px;font-weight:650;margin-bottom:4px">当前固件：—</div>' + s[j:]

# 4) fetchAbout -> fwDetailText + applyFwVersion（局部 setTxt）
old_fetch = cut(s, 'async function fetchAbout(){', 'let smartShiftSaved=null')
new_fetch = """function fwDetailText(s){
  const fv=s.fwFull||s.fwVersion||'';
  const parts=[];
  if(s.fwUpstream)parts.push('基线 '+s.fwUpstream);
  if(s.fwPatch)parts.push('补丁 '+s.fwPatch);
  if(s.fwDeveloper)parts.push('开发者 '+s.fwDeveloper);
  if(s.fwLang)parts.push('语言 '+s.fwLang);
  if(s.fwChip)parts.push('芯片 '+s.fwChip);
  if(s.fwBuildDate)parts.push('编译 '+s.fwBuildDate);
  return {fv,detail:parts.join('  ·  ')};
}
function applyFwVersion(s){
  const f=fwDetailText(s);
  const setTxt=(id,value)=>{const el=$(id);if(el)el.textContent=diagValue(value)};
  if(f.fv)setTxt('aboutFirmwareVersion',f.fv);
  setTxt('aboutFirmwareDetail',f.detail);
  setTxt('sysFw','Tesla-P4CAN-Ultra '+(f.fv||'—'));
  setTxt('profileVersion',f.fv||'—');
  const ov=$('otaCurrentVer');if(ov)ov.textContent='当前固件：'+(f.fv||'—');
  return f.fv;
}
async function fetchAbout(){
  try{const s=await jget('/api/system/stats?section=system');if(!applyFwVersion(s)&&!$('aboutFirmwareVersion').textContent)$('aboutFirmwareVersion').textContent='无法获取';}
  catch(e){if(!$('aboutFirmwareVersion').textContent)$('aboutFirmwareVersion').textContent='无法获取';}
}
"""
s = s.replace(old_fetch, new_fetch, 1)

# 5) renderSystemDiagnostics 内改用 applyFwVersion
old_line = " if('fwVersion'in s){put('aboutFirmwareVersion',s.fwVersion);put('sysFw','Tesla-P4CAN-Ultra '+s.fwVersion);put('profileVersion','huangye · '+s.fwVersion)}"
assert old_line in s
s = s.replace(old_line, " if('fwVersion'in s)applyFwVersion(s);", 1)

# 6) 后排安全带设置行（对齐上游 v3.48.x 的 role/data-item 属性）
i = s.find('data-panel="panelTlssc"')
assert i > 0
i = s.rfind('<div', 0, i)
assert i > 0
row = row.replace('<div class="listrow clickable" data-panel="panelRearBelt"',
                  '<div role="button" tabindex="0" data-item="rearBelt" data-title="后排安全带提醒屏蔽" '
                  'data-icon="ShieldCheck" data-alias="后排安全带 提醒 儿童座椅" '
                  'class="listrow clickable" data-panel="panelRearBelt"')
s = s[:i] + row + '\n' + s[i:]

# 7) 后排安全带面板
i = s.find('<section class="panel" id="panelAbout">')
assert i > 0
s = s[:i] + panel + s[i:]

# 8) 后排安全带 JS
i = s.find('// ── Ultra Modules UI')
assert i > 0
s = s[:i] + js + '\n' + s[i:]

# 9) 打开面板时拉取状态
i = s.find("if(id==='panelWireless'&&typeof fetchWifi==='function')fetchWifi(true);")
assert i > 0
s = s[:i] + "if(id==='panelRearBelt'&&typeof fetchRearBelt==='function')fetchRearBelt();" + s[i:]

open(p, 'w', encoding='utf-8').write(s)
print('panel merged OK, bytes=', len(s))
for k in ['huangye', 'fushanhuang', 'otaCurrentVer', 'applyFwVersion', 'panelRearBelt',
          'fetchRearBelt', 'Freedom404', 'lipanlp']:
    print(' ', k, s.count(k))
