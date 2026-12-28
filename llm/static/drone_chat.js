// Navigation shares the assistant composer. No separate page, camera stream or chat API key.
(() => {
    'use strict';
    const $ = id => document.getElementById(id);
    $('jumpDrone').onclick = () => $('drone-controls').scrollIntoView({block:'start'});
    if (document.querySelector('.nav-tools')?.hidden) return;
    const input = $('messageInput');
    const placeholder = input.placeholder;
    const messages = $('messages');
    const modeName = () => mode === 'map_only' ? '地图直达' : 'VLN 模式';
    let mode = localStorage.getItem('hutb.vln.mode') === 'open' ? 'open' : 'map_only';
    let destination = false, draft = '', places = null, submitting = false, checking = false;
    let task = localStorage.getItem('hutb.vln.task') || '';
    let timer, progress, running = false;
    const preset = {
        fountain: ['喷泉', '文澜喷泉', '圆形喷泉'],
        court: ['篮球场', '长青里篮球场', '长青里球场'],
        pier: ['栈桥', '望潮栈桥']
    };
    const categories = {fountain: 'fountain', sports_court: 'court', pier: 'pier'};
    const phases = {queued:'已排队', recovering:'任务仍在运行，等待更新进度', preparing:'正在准备', searching:'搜索目标',
        navigating_to_map:'飞往地图地点', stopping:'正在刹停并确认悬停', approaching:'正在接近目标', unknown:'未找到任务'};
    function element(tag, text, cls) {
        const node = document.createElement(tag);
        if (text) node.textContent = text;
        if (cls) node.className = cls;
        return node;
    }
    function button(label, action) {
        const b = element('button', label, 'nav-link');
        b.type = 'button';
        b.onclick = action;
        return b;
    }
    function say(text, user = false) {
        const msg = element('div', text, 'message nav-reply '+(user ? 'user-message' : 'assistant-message'));
        messages.append(msg);
        return msg;
    }
    function picture(url, title, errorHint = '请联网后重新点击「地图预览」，或将原图放入 vln/map_data。仍可搜索地点。') {
        const link = element('a', title);
        link.href = url;
        link.target = '_blank';
        link.rel = 'noopener';
        const img = element('img', '', 'chat-img');
        img.alt = title;
        img.src = url;
        img.onerror = () => link.replaceWith(element('span', title+'加载失败，'+errorHint));
        link.append(img);
        return link;
    }
    function taskImageTitle(status) {
        // The worker can save target.png even when the approach is interrupted.
        switch (status) {
            case 'arrived': return '最终确认图';
            case 'target_lost': return '最后检测画面';
            case 'cancelled': return '取消前画面';
            default: return '最后采集画面';
        }
    }
    async function api(url, options) {
        const response = await fetch(url, {cache:'no-store', ...options});
        const body = await response.json();
        if (!response.ok) throw Error(typeof body.detail === 'string' ? body.detail : '请求失败，请检查服务。');
        return body;
    }
    async function invoke(tool, args) {
        const body = new URLSearchParams({tool, args: JSON.stringify(args)});
        const result = await api('/tool', {method:'POST', body});
        if (!result.success) throw Error(result.message || '工具执行失败');
        return result.data;
    }
    async function catalog() {
        if (!places) places = (await api('/vln/places')).places;
        return places;
    }
    function labels(place) {
        return [place.id, place.id.replace(/^T10-/, ''), place.name, place.address, ...place.aliases];
    }
    async function preview() {
        const reply = say('Town10HD · 澄湾城区 · 点击图片查看原图。首次预览会下载两张地图（共约 25.5 MB），缓存后可离线查看。');
        const jump = element('div', '', 'quick-btns');
        const lookup = element('div');
        const grid = element('div', '', 'nav-maps');
        for (const [kind, title, ratio] of [['places','地名详图','4096 / 3520'], ['buildings','建筑门牌图','3840 / 3900']]) {
            const link = picture('/vln/maps/'+kind+'.png', title);
            // Reserve space so the second image loading cannot move the first one.
            const img = link.querySelector('img');
            img.style.aspectRatio = 'auto '+ratio;
            const loading = element('span', ' · 正在加载，等待时可以搜索地点');
            link.insertBefore(loading, img);
            img.onload = () => loading.remove();
            const slot = element('div');
            slot.append(link);
            grid.append(slot);
            jump.append(button('定位到'+title, () => slot.scrollIntoView({block:'start'})));
        }
        reply.append(jump, lookup, grid);
        requestAnimationFrame(() => {
            if (reply === messages.lastElementChild)
                messages.scrollTop += reply.getBoundingClientRect().top - messages.getBoundingClientRect().top - 8;
        });
        try {
            const entries = await catalog();
            const search = element('input', '', 'nav-search');
            search.placeholder = '搜索地名、地址或编号，例如文化中心、B07';
            search.setAttribute('aria-label','搜索地图地点');
            const choices = element('div', '', 'nav-choices');
            function filter() {
                const query = search.value.trim().toLowerCase();
                const matches = entries.filter(p => labels(p).some(t => t && t.toLowerCase().includes(query)));
                choices.replaceChildren();
                for (const place of matches) {
                    const b = button(place.id.slice(4)+' · '+place.name, () => enter(place.name));
                    b.title = place.address;
                    choices.append(b);
                }
                if (!matches.length) choices.textContent = '没有匹配地点，请换个名称或门牌号。';
            }
            search.oninput = filter;
            filter();
            lookup.append(search, choices);
        } catch (err) { lookup.append(element('p', '地点搜索暂不可用。')); }
    }

    const dialog = $('qwenDialog');
    async function keyDialog() {
        $('qwenError').textContent = '';
        $('qwenInput').value = '';
        $('qwenInfo').textContent = '正在检查本机配置…';
        dialog.showModal();
        $('qwenInput').focus();
        try {
            const state = await api('/vln/state');
            $('qwenInfo').textContent = state.qwen_configured ?
                '已有密钥配置。保存新密钥将替换当前用户的加密文件。' : '尚未设置百炼密钥。';
        } catch { $('qwenInfo').textContent = '无法读取配置状态。'; }
    }
    $('qwenClose').onclick = () => dialog.close();
    dialog.onclose = () => { $('qwenInput').value = ''; };
    $('qwenForm').onsubmit = async e => {
        e.preventDefault();
        const key = $('qwenInput').value.trim();
        $('qwenInput').value = '';
        $('qwenSave').disabled = true;
        try {
            await api('/vln/qwen-key',{method:'POST',headers:{'Content-Type':'application/json'},
                body:JSON.stringify({key})});
            dialog.close();
            say('Qwen Key 已加密保存，新任务会自动读取。未调用百炼验证额度或有效性。');
        } catch (err) { $('qwenError').textContent = err.message; }
        finally { $('qwenSave').disabled = false; }
    };
    function setMode(next) {
        mode = next;
        localStorage.setItem('hutb.vln.mode',mode);
        const direct = mode === 'map_only';
        $('navDirect').setAttribute('aria-pressed',String(direct));
        $('navVisual').setAttribute('aria-pressed',String(!direct));
        $('navHint').textContent = direct ? '地图直达 · 按地名或编号飞往地图坐标。' :
            'VLN · 喷泉、篮球场和栈桥支持本地识别。其他描述会发给 Qwen 解析。';
        if (destination) updatePrompt();
    }
    function updatePrompt() {
        $('navPromptLabel').textContent = modeName()+' · 输入目的地后发送，Esc 退出';
        input.placeholder = mode === 'map_only' ? '例如：文化中心正门、T10-P11、B07' : '例如：找文澜喷泉，在距离目标 30 米处悬停';
    }
    function enter(text = '') {
        if (!destination) draft = input.value;
        destination = true;
        $('navPrompt').hidden = false;
        updatePrompt();
        input.value = text;
        input.focus();
        input.scrollIntoView({block:'nearest'});
    }
    function exit() {
        if (!destination) return;
        destination = false;
        $('navPrompt').hidden = true;
        input.placeholder = placeholder;
        input.value = draft;
        draft = '';
        input.focus();
    }
    function navigateArgs(text, selectedMode, entries) {
        const args = {instruction:text, navigation_mode:selectedMode, cloud_budget:0};
        const target = text.replace(/^(请)?(帮我)?(前往|飞往|飞到|找到|寻找|找|去)/,'')
            .replace(/[，,。！! ]+$/,'').trim();
        const matches = entries.filter(p => labels(p).some(t => t && t.toLowerCase() === target.toLowerCase()));
        const place = matches.length === 1 ? matches[0] : null;
        if (place) args.map_prior = place.id;
        if (selectedMode === 'map_only') return args;
        const simple = target.match(/^([^，,。]+?)(?:[，, ]*(?:在)?(?:距离|距)?(?:目标)?\s*(\d+(?:\.\d+)?)\s*米(?:处)?(?:悬停)?)?$/);
        const profile = categories[place?.category] || Object.keys(preset).find(k => preset[k].includes(simple?.[1]));
        if (profile) {
            args.target_profile = profile;
            if (simple?.[2]) args.standoff_m = Number(simple[2]);
        }
        return args;
    }
    function controls() {
        $('navCancel').disabled = !running;
        $('navGo').disabled = checking || submitting || running;
        $('navCheck').disabled = checking || submitting || running;
    }
    let setupPanel, setupTimer;
    async function setupGuide() {
        if (setupPanel?.isConnected) {
            setupPanel.focus();
            return;
        }
        const msg = setupPanel = element('dialog','','nav-installer');
        const heading = element('h3','导航组件');
        heading.id = 'navInstallerHeading';
        msg.setAttribute('aria-labelledby', heading.id);
        document.body.append(msg);
        const info = element('p','正在检测设备…');
        const actions = element('div','', 'nav-install-actions');
        const note = element('p','地图版无需视觉模型。视觉版含地图，需 Git 和约 290 MB 权重，依赖另计。MobileCLIP2-B 限非商业科研，请先阅读 vln/THIRD_PARTY_NOTICES.md。');
        const status = element('div','');
        status.setAttribute('role','status');
        const close = button('关闭', () => msg.close());
        msg.addEventListener('close', () => { clearTimeout(setupTimer); msg.remove(); });
        msg.append(heading, info, actions, status, note, close);
        msg.showModal();
        async function update(action = 'info') {
            if (!msg.isConnected) return;
            for (const btn of actions.children) btn.disabled = true;
            try {
                const data = await api('/vln/setup?action='+action, {
                    method:'POST', headers:{'Content-Type':'application/json'}, body:'{}'
                });
                if (!msg.isConnected) return;
                const names = {map:'地图直达',cpu:'CPU 视觉',gpu:'NVIDIA 视觉'};
                const busy = data.state === 'running';
                info.textContent = '当前 · '+(names[data.installed] || '未检测到内置安装记录')+
                    '　推荐 · '+names[data.recommended]+(data.git ? '' : '（未检测到 Git）');
                status.textContent = data.message || '仅修改项目内的独立环境。安装时请保持服务运行。';
                status.setAttribute('aria-busy',String(busy));
                status.className = data.state === 'failed' ? 'nav-check-fail' : (data.state === 'done' ? 'nav-check-ok' : '');
                actions.replaceChildren();
                for (const [key,label] of Object.entries({...names,check:'离线检查',repair:'修复'})) {
                    if (key === data.installed || (key === 'map' && data.installed)) continue;
                    const btn = button((names[key] ? '安装 ' : '')+label, () => {
                        if (data.installed && ['cpu','gpu'].includes(data.installed) && names[key] &&
                            !confirm('将替换现有推理环境中的 PyTorch 版本，确定继续？')) return;
                        update(key);
                    });
                    btn.disabled = busy ||
                        (['cpu','gpu'].includes(key) && !data.git);
                    if (key === data.recommended) btn.classList.add('nav-recommended');
                    actions.append(btn);
                }
                if (busy) setupTimer = setTimeout(() => update(), 1200);
            } catch (e) {
                info.textContent = '也可双击 install_vln.bat 管理导航组件。';
                status.textContent = e.message;
                actions.replaceChildren(button('重新检测', () => update()));
            }
        }
        await update();
    }
    function showSetup(state) {
        $('navSetup').textContent = state.setup || state.visual ? '安装与修复' : '组件管理';
    }
    async function checkEnvironment() {
        if (checking || submitting || running) return;
        checking = true;
        controls();
        const selected = mode;
        const title = modeName();
        const msg = say('正在检查' + title + '环境，请稍候…');
        msg.setAttribute('role','status');
        msg.scrollIntoView({block:'nearest'});
        try {
            const state = await api('/vln/state?check=' + selected);
            showSetup(state);
            msg.replaceChildren(element('strong', title + (state.navigation_ready ? ' · 环境检查通过' : ' · 暂未就绪')));
            for (const check of state.checks) {
                const row = element('div','', 'nav-check-row');
                row.append(element('span',(check.ok ? '✓ ' : '× ') + check.name,
                    check.ok ? 'nav-check-ok' : 'nav-check-fail'),element('span',check.detail));
                msg.append(row);
            }
            if (!state.checks.length) msg.append(element('div',state.error));
            if (selected === 'open' && !state.qwen_configured) {
                msg.append(element('div','预设目标无需密钥。自定义指令需要设置 Qwen Key。'));
            }
            if (!state.camera_profile && state.installed && !state.setup) {
                msg.append(element('div','导航相机启动配置异常，请检查 settings-vln-camera.json。'));
            }
            if (!state.navigation_ready) msg.append(button('重新检查',checkEnvironment));
        } catch (err) { msg.textContent = '检查失败，' + err.message; }
        finally {
            checking = false;
            controls();
            msg.scrollIntoView({block:'nearest'});
        }
    }
    function retry(text, selectedMode, reason, action) {
        const msg = say(reason);
        const row = element('div','','quick-btns');
        if (action) row.append(action);
        row.append(button('重新填写', () => {setMode(selectedMode);enter(text);}));
        msg.append(row);
    }
    async function start(text, selectedMode) {
        if (checking) { retry(text,selectedMode,'请等环境检查结束后再提交。'); return; }
        if (submitting || running) { say('已有导航任务，先查看进度或取消当前任务。'); return; }
        submitting = true;
        controls();
        say(modeName()+' · '+text,true);
        try {
            const state = await api('/vln/state');
            showSetup(state);
            if (state.active) { follow(state.active);return; }
            const error = selectedMode === 'open' ? state.visual : state.setup;
            if (error) {
                retry(text,selectedMode,error,button('安装与修复',setupGuide));
                return;
            }
            if (!state.carla || !state.air) {
                retry(text, selectedMode, '请先在「仿真模式」中选择「无人机模式」，等 Town10HD AIR 就绪后重新发送目的地。');
                return;
            }
            const args = navigateArgs(text,selectedMode,await catalog());
            if (selectedMode === 'open' && !args.target_profile) {
                if (!state.qwen_configured) {
                    retry(text,selectedMode,'自定义目标需要百炼密钥。',button('设置 Qwen Key',keyDialog));
                    return;
                }
                if (!confirm('这个目标需要将文字指令发送到百炼 Qwen 解析。是否继续？')) {
                    retry(text,selectedMode,'已取消发送，未启动导航。');return;
                }
            }
            const pending = say('正在检查导航环境，检查通过后自动启动…');
            let result;
            try { result = await invoke('start_vln_task',args); }
            finally { pending.remove(); }
            follow(result.task_id || result.active_task_id);
        } catch (err) { retry(text, selectedMode, err.message); }
        finally { submitting = false;controls(); }
    }

    function follow(id) {
        if (!id || (running && task === id)) return;
        clearTimeout(timer);
        task = id;
        localStorage.setItem('hutb.vln.task',task);
        running = true;
        controls();
        progress = say('');
        progress.setAttribute('aria-live','polite');
        progress.append(element('div','正在读取导航进度…'),button('取消导航',cancel));
        poll(id,progress);
    }
    async function poll(id,row) {
        if (row !== progress || !running) return;
        const line = row.firstElementChild;
        try {
            const d = await invoke('get_vln_task_status',{task_id:id});
            if (row !== progress) return;
            if (d.phase === 'finished' || d.phase === 'unknown') {
                running = false;
                controls();
                const distance = d.final_standoff_m ?? d.final_map_distance_m;
                row.replaceChildren(element('div',(d.message || phases[d.phase] || d.status) +
                    (distance != null ? ' 最终距离 '+Number(distance).toFixed(2)+' 米。' : '')));
                if (d.result_url) {
                    const link = element('a','查看任务报告');
                    link.href = d.result_url;link.target = '_blank';link.rel = 'noopener';
                    row.append(link);
                }
                if (d.image_url) {
                    row.append(picture(d.image_url, taskImageTitle(d.status), '请检查任务目录中的 target.png。'));
                }
                if (d.phase === 'unknown') localStorage.removeItem('hutb.vln.task');
                return;
            }
            const details = d.planned ? ' · 已观察 '+d.visited+' / '+d.planned : d.place || d.target || '';
            line.textContent = d.air_lost ? 'AIR 连接丢失，正在结束任务…' :
                d.heartbeat_stale ? '导航进程心跳异常，请检查仿真器。' :
                d.cancel_requested ? '正在取消，等待无人机停止…' :
                (phases[d.phase] || d.phase)+' '+details;
        } catch { line.textContent = '暂时无法读取导航状态，正在重试…'; }
        if (row === progress && running) timer = setTimeout(()=>poll(id,row),2200);
    }
    async function status(quiet = false) {
        try {
            const state = await api('/vln/state');
            showSetup(state);
            const active = state.active;
            if (active && (!running || active !== task)) follow(active);
            else if (!quiet) {
                if (running) progress.scrollIntoView({block:'nearest'});
                else if (task) follow(task);
                else say('暂无导航任务。点击「前往地点」后在对话框输入目的地。');
            }
        } catch (err) { if (!quiet) say(err.message); }
    }
    async function cancel() {
        if (!task || !running) {say('当前没有可取消的导航。');return;}
        try {
            const result = await invoke('cancel_vln_task',{task_id:task});
            if (result.requested && running) progress.firstElementChild.textContent = '已请求取消，等待停止…';
        } catch (err) { say(err.message); }
    }
    const shortcuts = {'地图预览':preview,'环境检查':checkEnvironment,'设置 Qwen Key':keyDialog,
        '地图直达':()=>setMode('map_only'),'VLN 模式':()=>setMode('open'),
        '前往地点':()=>enter(),'导航进度':()=>status(),'取消导航':cancel};
    function handle(text) {
        if (/sk-[a-zA-Z0-9_-]{12,}/.test(text)) {
            input.value = '';
            say('检测到可能的密钥，已阻止发送。请使用「设置 Qwen Key」。');
            return true;
        }
        if (destination) {
            exit();
            if (text !== '取消') start(text,mode);
            return true;
        }
        if (Object.hasOwn(shortcuts,text)) {
            input.value = '';
            shortcuts[text]();
            if (text === '地图直达' || text === 'VLN 模式') {
                say('已选择'+modeName()+'，请在下方输入目的地。');
                enter();
            }
            return true;
        }
        return false;
    }
    $('navMap').onclick = preview;
    $('navSetup').onclick = setupGuide;
    $('navCheck').onclick = checkEnvironment;
    $('navKey').onclick = keyDialog;
    $('navDirect').onclick = () => setMode('map_only');
    $('navVisual').onclick = () => setMode('open');
    $('navGo').onclick = () => enter();
    $('navStatus').onclick = () => status();
    $('navCancel').onclick = cancel;
    $('navExit').onclick = exit;
    input.addEventListener('keydown',event => {if (event.key === 'Escape') exit();});
    window.droneChat = {handle,exit,status};
    setMode(mode);
    status(true);
    if (location.hash === '#drone-controls') window.addEventListener('load',() => $('jumpDrone').click());
})();
