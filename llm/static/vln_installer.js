// The browser chooses a capability. Only the local setup API can install packages.
(() => {
    'use strict';
    const guide = '/vln/manual';
    const book = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round" aria-hidden="true"><path d="M12 6Q8 3 2 5v14q6-2 10 1 4-3 10-1V5q-6-2-10 1Zm0 0v14"/></svg>';
    const mapArt = `<svg viewBox="0 0 320 100" aria-hidden="true">
      <rect width="320" height="100" fill="#e6f3fc"/>
      <path fill="#c1e4f8" d="M-7 16L80 56 142 40 250 106h-82l-29-40-71 12L-7 44Z"/>
      <g fill="none" stroke="#fff" stroke-width="7"><path d="m0 94 124-71 174 82M81-8l75 109M320 6 139 103M249-8l52 111M-8 6l86 37"/></g>
      <path fill="#a0ddcf" d="m14 89 47-26 25 33-64 1zM240 31l-39-19 37-13 16 22z"/>
      <path d="M68 75h58q10 0 10-10V54q0-9 9-9h39q10 0 10 10v7q0 10 10 10h40" fill="none" stroke="#147a9f" stroke-width="4" stroke-dasharray="6 7" stroke-linecap="round"/>
      <circle cx="68" cy="75" r="8" stroke="white" fill="#09859b" stroke-width="4"/>
      <ellipse cx="244" cy="73" rx="19" ry="5" fill="#95cbe3"/>
      <path fill="#077a99" d="M244 73Q221 49 221 35a23 23 0 0 1 46 0q0 14-23 38Z"/><circle cx="244" cy="35" r="9" fill="white"/>
    </svg>`;
    const visionArt = `<svg viewBox="0 0 320 100" aria-hidden="true">
      <rect width="320" height="100" fill="#e9edff"/>
      <circle cx="159" cy="66" r="61" fill="#f6f8ff"/>
      <path fill="#d1dafa" d="M0 75V53h19V33h33v23h10V44h16v29h137V50h40V24h28v42h11V41h26v56H0z"/>
      <path fill="#bccbf7" d="M0 74h320v26H0z"/><ellipse cx="160" cy="84" rx="78" ry="9" fill="#95aff1"/>
      <g stroke="#425bc5" fill="none" stroke-width="3.5" stroke-linecap="round">
        <path d="M91 33V17h18m102 0h18v16m0 35v16h-18m-102 0H91V68"/>
        <path d="M160 59V29m0 20q-18-42-35-9m35 9q18-42 35-9M160 66q-36-34-46-2m46 2q36-34 46-2" stroke="#45a7e2"/>
      </g>
      <path fill="#4057c6" d="M133 42h54q-3 12-22 14v15h-10V56q-19-2-22-14M111 68h98q-9 14-49 14t-49-14"/>
      <path d="M226 28v-8m-4 4h8" stroke="#fff" stroke-width="2"/><circle cx="160" cy="22" r="4" fill="#419ddd"/>
    </svg>`;
    const choice = (value, art, title, desc, example, foot) => `
        <label class="vi-choice">
          <input type="radio" name="navigation-plan" value="${value}">
          <span class="vi-art">${art}</span>
          <span class="vi-copy"><strong>${title}${value === 'vision' ? '<span class="vi-badge">推荐体验</span>' : ''}</strong>
          <span>${desc}</span><span class="vi-example">“${example}”</span>
          <small>${foot}</small></span>
        </label>`;
    const template = `
      <header><h2 id="vi-title">无人机导航</h2>
        <a class="vi-book" target="_blank" rel="noopener" href="${guide}#选择计算设备">${book}使用手册</a>
        <button data-op="close" class="vi-close" aria-label="关闭">×</button>
      </header>
      <div class="vi-body">
        <div id="vi-wait" role="status">正在检查本机环境…</div>
        <section id="vi-plans" hidden>
          <h3 id="vi-question">你希望无人机怎么飞？</h3>
          <div class="vi-plans" role="radiogroup" aria-labelledby="vi-question">
            ${choice('map',mapArt,'基础导航','按地图中的地点名称或编号飞行。','飞到文化中心正门','无需下载视觉模型')}
            ${choice('vision',visionArt,'智能视觉导航','包含基础导航，还能用摄像头寻找并接近目标。','找到文澜喷泉，在 30 米外悬停','模型约 290 MB，运行依赖另计')}
          </div>
        </section>
        <section id="vi-current" hidden>
          <h3>已安装的导航功能</h3>
          <div class="vi-installed">
            <div class="vi-mini"></div><div><strong id="vi-version"></strong><p id="vi-summary"></p></div>
          </div>
          <div class="vi-row">
            <button data-op="check">检查安装环境</button>
            <button data-op="repair">自动修复</button>
            <button data-op="upgrade" hidden>升级到智能视觉导航</button>
          </div>
        </section>
        <section id="vi-options" hidden>
          <p id="vi-tip" class="vi-tip" role="status"></p>
          <details id="vi-advanced">
            <summary>高级设置</summary>
            <div class="vi-fields"><label for="vi-device">视觉推理设备</label>
              <select id="vi-device">
                <option value="auto">自动选择（推荐）</option>
                <option value="cpu">仅使用 CPU</option>
                <option value="gpu">使用 NVIDIA GPU 加速</option>
              </select>
            </div>
            <p id="vi-hardware"></p>
            <p>只修改项目内的导航环境 vln/.venv。切换设备会替换 PyTorch 版本。</p>
          </details>
          <p id="vi-terms" class="vi-muted">部分视觉模型仅限非商业科研。<a href="${guide}?page=license" target="_blank" rel="noopener">查看使用许可</a></p>
        </section>
        <section id="vi-outcome" tabindex="-1" hidden>
          <div class="vi-state" aria-hidden="true"></div>
          <h3 id="vi-heading"></h3>
          <p id="vi-detail" role="status"></p>
          <div id="vi-track" hidden></div>
          <p id="vi-help"></p>
          <a id="vi-next" target="_blank" rel="noopener"></a>
          <button data-op="cpu" hidden>改用电脑处理器安装</button>
        </section>
        <p role="alert" id="vi-warning" hidden></p>
      </div>
      <footer>
        <button data-op="preview" class="vi-bare">仅预览地图</button>
        <button data-op="back">取消</button>
        <button data-op="primary" class="vi-primary" hidden>开始安装</button>
      </footer>`;

    const visual = p => p === 'gpu' || p === 'cpu';
    const name = p => visual(p) ? '智能视觉导航' : '基础导航';
    window.openNavigationSetup = function ({api, preview, check}) {
        if (document.getElementById('vln-installer')) return;
        const panel = document.createElement('dialog');
        panel.id = 'vln-installer';
        panel.setAttribute('aria-labelledby','vi-title');
        panel.innerHTML = template;
        const $ = s => panel.querySelector(s);
        const op = key => $('[data-op="'+key+'"]');
        const device = $('#vi-device');
        const main = op('primary');
        const back = op('back');
        let current, action, timer, screen, waiting = false;
        const busy = () => screen === 'running';
        const plan = () => $('input:checked')?.value;
        const target = () => device.value === 'auto' ? current.recommended : device.value;
        function view(next) {
            screen = next;
            for (const id of ['wait','plans','current','outcome']) {
                $('#vi-'+id).hidden = id !== next && !(id === 'outcome' && ['failed','running','done'].includes(next));
            }
            $('#vi-options').hidden = $('#vi-warning').hidden = true;
            op('preview').hidden = busy();
            main.hidden = true;
            back.textContent = busy() ? '后台运行' : next === 'plans' ? '取消' : '关闭';
            $('.vi-body').scrollTop = 0;
        }
        function configure() {
            const installed = current.installed;
            const choosing = screen === 'plans';
            const smart = choosing ? plan() === 'vision' : visual(installed);
            const selected = smart ? target() : 'map';
            const manual = device.value !== 'auto';
            action = selected;
            $('#vi-options').hidden = !smart;
            $('#vi-terms').hidden = !choosing && selected === installed;
            $('#vi-hardware').textContent = current.device ? '检测到的显卡 · '+current.device : '未检测到可用的 NVIDIA 显卡。';
            let tip = '将使用电脑处理器进行识别，无需独立显卡。';
            if (selected === 'gpu') {
                tip = manual ? '将使用 NVIDIA 显卡加速，安装后会验证是否可用。' :
                    '检测到 NVIDIA 显卡，将优先使用硬件加速，安装后自动验证。';
            }
            if (!choosing && selected === installed) {
                tip = '已选择当前设备，无需切换。';
            } else if (!choosing && !manual) {
                tip = selected === 'gpu' ? '检测到 NVIDIA 显卡，可切换到硬件加速。' :
                    '暂时无法确认显卡支持加速，可切换到电脑处理器。';
            }
            $('#vi-tip').textContent = tip;
            const change = !choosing && smart && selected !== installed;
            main.hidden = !choosing && !change;
            if (choosing) $('.vi-badge').hidden = !current.git;
            main.textContent = choosing ? '开始安装' : selected === 'gpu' ? '切换到显卡加速' : '改用电脑处理器';
            const warning = $('#vi-warning');
            warning.replaceChildren();
            const reason = current.external ? '当前使用外部导航环境或模型，请在原目录维护。' :
                current.busy ? '无人机正在导航，请在任务结束后再安装或检查。' :
                (choosing || change) && !current.client ? '缺少配套的仿真器客户端，请先准备 HUTB。' :
                (choosing || change) && smart && !current.git ? '智能视觉导航需要 Git。安装 Git 并重启网页服务后再试，或先选择基础导航。' :
                (choosing || change) && smart && selected === 'gpu' && current.recommended !== 'gpu' ?
                    '没有检测到兼容的显卡驱动，请更新驱动或选择自动模式。' : '';
            if (reason) {
                warning.textContent = reason+' ';
                const link = document.createElement('a');
                link.target = '_blank';
                link.rel = 'noopener';
                const git = reason.includes('Git');
                link.href = git ? 'https://git-scm.com/downloads/win' : guide+'#准备环境';
                link.textContent = git ? '下载 Git' : '查看手册';
                warning.append(link);
            }
            warning.hidden = !reason;
            if (choosing && installed === 'map' && !smart) main.textContent = '已安装';
            main.disabled = !!reason || (choosing && installed === 'map' && !smart);
            op('check').disabled = current.external || current.busy;
            op('repair').disabled = current.external || current.busy || !current.client;
            if (!choosing) {
                $('#vi-version').textContent = name(installed);
                $('#vi-summary').textContent = smart ?
                    (installed === 'gpu' ? '当前使用显卡加速。' : '当前使用电脑处理器识别目标。') + '已包含基础导航。' :
                    '可按地点名称或编号飞行。';
                $('.vi-mini').innerHTML = smart ? visionArt : mapArt;
                op('upgrade').hidden = smart;
                back.textContent = '完成';
            }
        }
        function settings(choose = !current.installed) {
            view(choose ? 'plans' : 'current');
            if (choose) {
                const choice = current.installed === 'map' || current.git ? 'vision' : 'map';
                $('input[value="'+choice+'"]').checked = true;
                back.textContent = current.installed ? '返回' : '取消';
            }
            device.value = 'auto';
            $('#vi-advanced').open = false;
            configure();
        }
        function result(data) {
            const ok = data.state === 'done';
            const checking = data.action === 'check';
            const repair = data.action === 'repair';
            const profile = data.installed || data.action;
            const text = checking ? '检查' : repair ? '修复' : '安装';
            if (screen !== data.state) {
                view(data.state);
                $('#vi-outcome').focus();
            }
            $('.vi-state').classList.toggle('failed', data.state === 'failed');
            $('.vi-state').textContent = busy() ? '' : ok ? '✓' : '!';
            $('#vi-heading').textContent = busy() ? '正在'+text+(checking || repair ? '导航环境' : name(data.action)) :
                ok ? (checking ? '安装环境检查通过' : name(profile)+text+'完成') : text+'未完成';
            $('#vi-detail').textContent = ok ? '已通过本机安装检查。' : data.message;
            const track = $('#vi-track');
            track.hidden = !busy();
            if (busy()) {
                const phases = checking ? ['检查环境','验证组件'] : ['准备环境','安装依赖','验证组件'];
                if (!checking && (visual(data.action) || (repair && visual(profile)))) phases.push('校验模型');
                const stage = Math.min(checking && data.stage ? 1 : data.stage || 0, phases.length-1);
                track.replaceChildren(...phases.map((label,i) => {
                    const item = document.createElement('span');
                    item.className = i <= stage ? 'active' : '';
                    item.textContent = (i < stage ? '✓ ' : '') + label;
                    return item;
                }));
            }
            const gpuFailure = data.action === 'gpu' || ((checking || repair) && profile === 'gpu');
            $('#vi-help').textContent = busy() ? '可以关闭此窗口，稍后再打开「导航设置」查看进度。请保持 MCP 服务运行。' :
                ok ? '请先切换到「无人机模式」，再检查飞行环境。检查不会自动起飞。' :
                gpuFailure ? '如果显卡不兼容，可改用电脑处理器。两种方式都支持视觉搜索。' :
                '请检查网络及可用磁盘空间。详细记录见 logs/vln-setup.log。';
            $('#vi-next').hidden = busy();
            $('#vi-next').textContent = ok ? '查看首次飞行教程' : '查看常见问题';
            $('#vi-next').href = guide + (ok ? '#检查飞行环境' : '#常见问题');
            op('cpu').hidden = busy() || ok || data.busy || data.external || !data.git || !data.client || !gpuFailure;
            main.hidden = busy();
            main.disabled = false;
            main.textContent = ok ? '检查飞行环境' : '返回设置';
            if (!busy()) back.textContent = '关闭';
        }
        async function update(request = 'info', polling = false) {
            if (waiting || !panel.open) return;
            waiting = true;
            main.disabled = true;
            if (request !== 'info') {
                view('wait');
                $('#vi-wait').textContent = '正在提交请求，请保持 MCP 服务运行…';
            }
            try {
                const data = await api('/vln/setup?action='+request, {
                    method:'POST', headers:{'Content-Type':'application/json'}, body:'{}'
                });
                if (!panel.open) return;
                current = data;
                if (data.state === 'running') {
                    result(data);
                    timer = setTimeout(() => update('info',true),1200);
                } else if ((polling || request !== 'info' || data.state === 'failed') && data.state !== 'idle') {
                    result(data);
                } else settings();
            } catch (e) {
                if (!panel.open) return;
                view('error');
                $('#vi-warning').hidden = false;
                $('#vi-warning').textContent = e.message+' 也可双击项目根目录的 install_vln.bat。';
                main.hidden = main.disabled = false;
                main.textContent = '重新检测';
            } finally { waiting = false; }
        }
        function apply(next) {
            if (visual(current.installed) && visual(next) && next !== current.installed &&
                !confirm('切换推理设备会替换当前导航环境中的 PyTorch 版本，确定继续？')) return;
            update(next);
        }
        panel.addEventListener('change', configure);
        panel.addEventListener('click', event => {
            const key = event.target.closest('button')?.dataset.op;
            if (!key) return;
            if (key === 'close') panel.close();
            else if (key === 'preview') { panel.close(); preview(); }
            else if (key === 'back') {
                if (screen === 'plans' && current.installed) settings(false);
                else panel.close();
            } else if (key === 'upgrade') settings(true);
            else if (key === 'check' || key === 'repair' || key === 'cpu') apply(key);
            else if (key === 'primary') {
                if (screen === 'error') update();
                else if (screen === 'failed') settings();
                else if (screen === 'done') { panel.close(); check(visual(current.installed) ? 'open' : 'map_only'); }
                else apply(action);
            }
        });
        panel.addEventListener('close', () => { clearTimeout(timer); panel.remove(); }, {once:true});
        document.body.append(panel);
        panel.showModal();
        view('wait');
        update();
    };
})();
