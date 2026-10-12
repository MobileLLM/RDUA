const $ = (id) => document.getElementById(id);
const selectors = ['root', 'suite', 'layout', 'candidate', 'task', 'seed'];
let catalog = { roots: [] };
let details = null;
let requestVersion = 0;

function node(tag, text, className) {
    const element = document.createElement(tag);
    if (text !== undefined) element.textContent = text;
    if (className) element.className = className;
    return element;
}

function options(id, items, preferred) {
    const select = $(id);
    select.replaceChildren(...items.map((item) => {
        const option = node('option', item.label ?? item.id);
        option.value = item.id;
        return option;
    }));
    if (items.some((item) => item.id === preferred)) select.value = preferred;
    select.disabled = !items.length;
}

function currentRoot() {
    return catalog.roots.find((root) => root.id === $('root').value);
}

function currentSuite() {
    return currentRoot()?.suites.find((suite) => suite.id === $('suite').value);
}

function currentTask() {
    return details?.tasks.find((task) => task.id === $('task').value);
}

async function getJSON(url) {
    const response = await fetch(url, { cache: 'no-store' });
    if (!response.ok) throw new Error(`Could not load results (${response.status}).`);
    return response.json();
}

function clearResults(message) {
    details = null;
    options('task', []);
    options('seed', []);
    $('summary').replaceChildren(node('p', message, 'muted'));
    $('videos').replaceChildren(node('div', message, 'empty'));
    $('episode').replaceChildren();
    $('camera-count').textContent = '';
    for (const id of ['play', 'pause', 'restart']) $(id).disabled = true;
}

function changeRoot(preferred = {}) {
    options('suite', currentRoot()?.suites ?? [], preferred.suite);
    changeSuite(preferred);
}

function changeSuite(preferred = {}) {
    options('layout', currentSuite()?.layouts ?? [], preferred.layout);
    changeLayout(preferred);
}

function changeLayout(preferred = {}) {
    const layout = currentSuite()?.layouts.find((item) => item.id === $('layout').value);
    options('candidate', (layout?.candidates ?? []).map((id) => ({ id })), preferred.candidate);
    loadCandidate(preferred);
}

async function loadCandidate(preferred = {}) {
    const version = ++requestVersion;
    clearResults('Loading results…');
    $('notice').textContent = '';
    if (!$('candidate').value) {
        clearResults('No candidates found in this folder.');
        return;
    }
    const parts = ['root', 'suite', 'layout', 'candidate'].map((id) => encodeURIComponent($(id).value));
    try {
        const result = await getJSON(`/api/candidate/${parts.join('/')}`);
        if (version !== requestVersion) return;
        details = result;
        $('notice').textContent = result.warnings.join(' · ');
        options('task', details.tasks, preferred.task);
        changeTask(preferred.seed);
    } catch (error) {
        if (version !== requestVersion) return;
        clearResults('Results could not be loaded.');
        $('notice').textContent = error.message;
    }
}

function metric(label, value) {
    const card = node('div', undefined, 'metric');
    card.append(node('strong', value), node('span', label));
    return card;
}

function number(value) {
    return typeof value === 'number' ? value.toLocaleString(undefined, { maximumFractionDigits: 3 }) : '—';
}

function percent(value) {
    return typeof value === 'number' ? `${(value * 100).toFixed(1)}%` : '—';
}

function disclosure(title, text) {
    const block = node('details');
    block.append(node('summary', title), node('pre', text));
    return block;
}

function renderSummary() {
    if (!details) return;
    const report = details.summary;
    const metrics = report.metrics ?? {};
    const container = $('summary');
    container.replaceChildren();
    container.append(node('span', report.status ?? 'Not evaluated', `badge ${report.status?.includes('error') ? 'error' : ''}`));
    if (report.mode) container.append(node('p', report.mode, 'muted'));
    const cards = node('div', undefined, 'metrics');
    cards.append(metric('Success rate', percent(metrics.success_rate)),
        metric('Module cost', number(metrics.module_cost)),
        metric('Episodes', number(metrics.episode_count)),
        metric('Errors', number(metrics.error_count)),
        metric('Effort efficiency', number(metrics.effort_efficiency)),
        metric('Wall time (seconds)', number(report.wall_time_sec)));
    container.append(cards);
    const table = node('table');
    const header = node('tr');
    ['Task', 'Success', 'Cost', 'Efficiency'].forEach((label) => header.append(node('th', label)));
    const thead = node('thead');
    thead.append(header);
    const tbody = node('tbody');
    for (const task of details.tasks) {
        const row = node('tr', undefined, task.id === $('task').value ? 'selected' : '');
        const name = node('td');
        const button = node('button', task.id);
        button.addEventListener('click', () => {
            $('task').value = task.id;
            changeTask();
        });
        name.append(button);
        row.append(name, node('td', percent(task.summary.success_rate)),
            node('td', number(task.summary.module_cost)), node('td', number(task.summary.effort_efficiency)));
        tbody.append(row);
    }
    table.append(thead, tbody);
    const wrap = node('div', undefined, 'table-wrap');
    wrap.append(table);
    container.append(wrap);
    for (const error of report.errors ?? []) {
        container.append(node('p', typeof error === 'string' ? error : error.message ?? JSON.stringify(error), 'error-message'));
    }
    const design = disclosure('Design thinking · design.md', details.design || 'No design.md available for this candidate.');
    design.open = true;
    container.append(design);
    if (details.feedback) container.append(disclosure('Evaluation feedback', details.feedback));
    container.append(disclosure('Full summary JSON', JSON.stringify(report, null, 4)));
}

function changeTask(preferredSeed) {
    const task = currentTask();
    options('seed', (task?.seeds ?? []).map((seed) => ({ id: seed.id, label: seed.id.replace('seed_', 'Seed ') })), preferredSeed);
    renderSummary();
    renderVideos();
}

function renderVideos() {
    const task = currentTask();
    const seed = task?.seeds.find((item) => item.id === $('seed').value);
    const videos = seed?.videos ?? [];
    $('videos').replaceChildren();
    $('episode').replaceChildren();
    $('camera-count').textContent = `${videos.length} camera${videos.length === 1 ? '' : 's'}`;
    for (const id of ['play', 'pause', 'restart']) $(id).disabled = !videos.length;
    if (!videos.length) {
        $('videos').append(node('div', 'No camera recordings for this episode. Check the evaluation status and errors below.', 'empty'));
    }
    for (const camera of videos) {
        const figure = node('figure');
        const video = node('video');
        video.controls = true;
        video.preload = 'metadata';
        video.playsInline = true;
        video.muted = true;
        video.src = camera.url;
        video.setAttribute('aria-label', `${task.id} · ${seed.id} · ${camera.camera}`);
        video.addEventListener('error', () => figure.append(node('p', 'This recording could not be played in your browser.', 'error-message')), { once: true });
        figure.append(node('figcaption', camera.camera), video);
        $('videos').append(figure);
    }
    if (seed && Object.keys(seed.episode).length) {
        const episode = seed.episode;
        $('episode').append(node('h3', 'Selected episode'),
            node('span', `${episode.status ?? 'Unknown'} · ${episode.success ? 'Success' : 'No success'}`, `badge ${episode.status === 'error' ? 'error' : ''}`),
            node('p', `${number(episode.steps)} steps · Return ${number(episode.return)} · ${number(episode.wall_time_sec)} s wall time`, 'muted'));
        for (const error of episode.errors ?? []) {
            $('episode').append(node('p', `${error.stage ?? episode.stage ?? 'Error'}: ${error.message ?? JSON.stringify(error)}`, 'error-message'));
        }
        $('episode').append(disclosure('Episode details', JSON.stringify(episode, null, 4)));
    }
}

async function refresh() {
    const preferred = Object.fromEntries(selectors.map((id) => [id, $(id).value]));
    ++requestVersion;
    clearResults('Loading results…');
    $('refresh').disabled = true;
    try {
        catalog = await getJSON('/api/catalog');
        options('root', catalog.roots.map((root) => ({ id: root.id, label: root.name + (root.available ? '' : ' (unavailable)') })), preferred.root);
        changeRoot(preferred);
    } catch (error) {
        $('notice').textContent = error.message;
        clearResults('Unable to load candidate folders. Use Refresh results to retry.');
    } finally {
        $('refresh').disabled = false;
    }
}

$('root').addEventListener('change', () => changeRoot());
$('suite').addEventListener('change', () => changeSuite());
$('layout').addEventListener('change', () => changeLayout());
$('candidate').addEventListener('change', () => loadCandidate());
$('task').addEventListener('change', () => changeTask());
$('seed').addEventListener('change', renderVideos);
$('refresh').addEventListener('click', refresh);
$('play').addEventListener('click', async () => {
    const results = await Promise.allSettled([...document.querySelectorAll('video')].map((video) => video.play()));
    if (results.some((result) => result.status === 'rejected')) $('notice').textContent = 'Some cameras could not start. Try their individual play controls.';
});
$('pause').addEventListener('click', () => document.querySelectorAll('video').forEach((video) => video.pause()));
$('restart').addEventListener('click', () => document.querySelectorAll('video').forEach((video) => { video.currentTime = 0; }));
refresh();
