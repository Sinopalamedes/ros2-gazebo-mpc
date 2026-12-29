"""Presentation only: top controls and route/RViz/Gazebo triptych."""
import re


def _base_layout(html,panel):
    script=html[html.index('<script>'):]
    world=re.search(r'<select id="world">.*?</select>',html).group()
    nav=panel.replace('<div id="scene-slot"></div>','<label class="scene-row">仿真场景'+world+'</label>')
    nav=nav.replace('<button id="nav-start" disabled>下发并执行</button>',
                    '<button id="nav-start" disabled>下发并执行</button><button id="cancel" class="secondary">取消任务</button>')
    preview_begin=nav.index('<div class="preview-heading">')
    preview_end=nav.index('<details id="navigation-help">')
    preview=nav[preview_begin:preview_end].replace('height="300"','height="500"')
    nav=(nav[:preview_begin]+nav[preview_end:]).replace('导航配置与预览','导航参数',1)
    begin=html.index('<details><summary>高级运行管理</summary>')
    end=html.index('<details><summary>高级多点任务与方案选择</summary>')
    maintenance=html[begin:end].replace('高级运行管理','运行维护')
    maintenance=re.sub(r'<p id="(?:connection|error)"[^>]*>.*?</p>','',maintenance)
    maintenance=maintenance.strip().removeprefix('<details><summary>运行维护</summary>').removesuffix('</details>')
    maintenance=maintenance.replace('<div class="card">','<div class="card process-manager" id="process-manager">',1)
    maintenance=maintenance.replace('<h2>运行管理</h2>','<h2>进程管理</h2>',1)
    maintenance=re.sub(r'<small>(.*?)</small>',r'<details><summary>进程操作说明</summary><small>\1</small></details>',maintenance)
    records='''<div class="records-links"><a href="/records" target="_blank" rel="noopener">记录与保存位置</a><a href="/details/navigation" target="_blank" rel="noopener">规划详情</a><a href="/report" target="_blank" rel="noopener">任务报告</a></div>'''
    close=maintenance.rfind('</div>')
    maintenance=maintenance[:close]+records+maintenance[close:]
    legacy=html[end:html.index('</section>',end)]
    # Duplicate overview/trace widgets remain only for legacy poll compatibility.
    return '''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>P2 导航控制台</title><style>
*{box-sizing:border-box}body{margin:0;background:#eef3f1;color:#153f3a;font:15px/1.5 "Segoe UI","Microsoft YaHei",sans-serif}
header{padding:16px 22px;background:#123d35;color:#fff;display:flex;justify-content:space-between;align-items:center;gap:12px}h1{font-size:22px;margin:0}h2{font-size:19px;margin:0 0 14px}h3{font-size:15px;margin:0}header p{margin:0;font-size:13px;opacity:.85}
main{padding:16px 18px}section{min-width:0}.card{padding:18px;background:#fff;border:1px solid #dce6e1;border-radius:12px;margin:0;box-shadow:0 2px 8px #123d3505}.top-controls{display:grid;grid-template-columns:minmax(0,1.7fr) minmax(0,1fr);gap:14px;align-items:start}.views-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px;margin-top:15px;align-items:stretch}.process-manager button{background:#fff;color:#286651;border-color:#bfd1c8;font-size:13px;padding:8px 10px;margin:3px 2px}.process-manager #close_p1,.process-manager #exit{color:#9b4b35}.process-manager .records-links{margin-top:14px;padding-top:12px;border-top:1px solid #e4ece7}.process-manager details{margin-top:12px}.route-panel .preview-heading{padding:0;margin:0 0 12px;border:0}.route-panel canvas{border-radius:7px}
button,select,input{font:inherit;max-width:100%}button{border:1px solid #167b59;border-radius:7px;background:#167b59;color:#fff;padding:9px 13px;cursor:pointer}button:disabled{opacity:.4;cursor:default}.secondary{background:#fff;color:#286651;border-color:#bfd1c8}select,input[type=number]{width:100%;border:1px solid #baccc3;border-radius:6px;background:#fff;color:#183f36;padding:8px;min-width:0}label{font-size:13px;color:#4b6a60}label select,label input[type=number]{display:block;margin-top:4px}
.scene-row{display:grid;grid-template-columns:70px 1fr;align-items:center;gap:10px}.scene-row select{margin:0}.algorithm-grid{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px;margin-top:12px}.endpoint-heading,.preview-heading{display:flex;justify-content:space-between;align-items:center;gap:10px;margin:16px 0 10px}#endpoint-tools{display:flex;gap:7px;flex-wrap:wrap}#endpoint-tools button{font-size:13px;padding:6px 9px}.endpoint-grid{display:grid;grid-template-columns:42px repeat(3,minmax(0,1fr));gap:9px;align-items:center}.endpoint-grid strong{font-size:14px;padding-top:20px}.action-row{display:flex;flex-wrap:wrap;gap:8px;margin-top:17px}#nav-dispatch{font-size:13px;min-height:20px;margin:10px 0 0}.preview-heading{padding-top:10px;border-top:1px solid #e7ede9}canvas{display:block;width:100%;height:auto;background:#f5f8f6;border-radius:8px}#tracking-status{font-size:12px;margin:7px 0}.muted{color:#6c8177}details{border-top:1px solid #e4ece7;padding-top:10px;margin-top:12px}summary{cursor:pointer;color:#497161;font-size:13px}details p{font-size:13px;color:#62786d}details label{display:block;margin-top:9px}.check-line input{margin-right:6px}a{color:#17654f;text-underline-offset:3px}.records-links{display:flex;flex-wrap:wrap;gap:9px 18px}.records-links a{font-size:14px}.records-card p{font-size:12px;margin:7px 0 0}.error{color:#ad3d27}#error:empty{display:none}#connection{font-size:12px;margin:0}pre{white-space:pre-wrap;word-break:break-word}
.frame{overflow:hidden;background:#fff;border:1px solid #dce6e1;border-radius:12px;margin:0}.frame-head{display:flex;justify-content:space-between;align-items:center;padding:10px 13px}.frame-head strong{font-size:15px}.frame-head span{font-size:12px;color:#678275}.frame img{display:block;width:100%;height:auto;border:0;background:#e4eae6}.frame a{display:block;color:inherit;text-decoration:none}
@media(min-width:1200px){.top-controls>.card:first-child{display:grid;grid-template-columns:1fr 1.2fr;gap:10px 16px}.top-controls>.card:first-child>h2{grid-column:1/-1;margin:0}.top-controls .algorithm-grid{margin:0}.top-controls .endpoint-heading{grid-column:1/-1;margin:0}.top-controls .endpoint-grid{grid-column:1/-1;grid-template-columns:42px repeat(3,minmax(0,1fr)) 42px repeat(2,minmax(0,1fr))}.top-controls .endpoint-grid>span{display:none}.top-controls .action-row{margin:0;align-items:center}.top-controls #nav-dispatch{margin:0;align-self:center}.top-controls #navigation-help{grid-column:1/-1;margin:0}}
[hidden]{display:none!important}@media(max-width:1100px){.top-controls{grid-template-columns:1fr}main{padding:12px}.card{padding:14px}.algorithm-grid{gap:8px}}@media(max-width:800px){header{padding:13px 15px;align-items:flex-start}h1{font-size:18px}.views-grid{grid-template-columns:1fr}.card{padding:15px}.endpoint-heading{align-items:flex-start;flex-direction:column}}@media(max-width:420px){.algorithm-grid{grid-template-columns:1fr 1fr}.algorithm-grid label:last-child{grid-column:1/-1}.endpoint-grid{grid-template-columns:34px repeat(3,minmax(0,1fr));gap:6px}.endpoint-grid input{padding:7px 5px}.action-row button{font-size:13px}header{display:block}}
</style><header><div><h1>P2 导航控制台</h1><p>配置 → 预览 → 执行</p></div><div><div id="phase">正在连接</div><p id="connection"></p></div></header><main><div class="top-controls" id="top-controls">'''+nav+maintenance+'''</div>
<p id="error" class="error" role="alert"></p><div class="views-grid" id="views-grid"><section class="card route-panel" id="route-view">'''+preview+'''</section><section class="frame" id="rviz-view"><div class="frame-head"><strong>RViz</strong><span id="rv-label">等待画面</span></div><a href="/frame/rviz" target="_blank" rel="noopener" title="打开原始画面"><img id="rv" alt="RViz实时画面"></a></section><section class="frame" id="gazebo-view"><div class="frame-head"><strong>Gazebo</strong><span id="gz-label">等待画面</span></div><a href="/frame/gazebo" target="_blank" rel="noopener" title="打开原始画面"><img id="gz" alt="Gazebo实时画面"></a></section></div><div hidden id="legacy-widgets">'''+legacy+'''</div></main>'''+script


def compact_layout(html,panel):
    from .viewports import enhance_workspace
    from .small_car_console import standard_layout
    return standard_layout(enhance_workspace(_base_layout(html,panel)))
