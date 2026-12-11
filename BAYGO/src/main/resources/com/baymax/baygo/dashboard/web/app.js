/* BAYGO Dashboard - runs in the browser or the BAYGO Dashboard app, talks to the server it came from. */
(function () {
  'use strict';

  var $ = function (id) { return document.getElementById(id); };
  var query = new URLSearchParams(window.location.search);
  // Control Hub, then a phone Robot Controller (Wi-Fi Direct). ?robot=http://host:port/ adds another.
  var ROBOT_URLS = ['http://192.168.43.1:8099/', 'http://192.168.49.1:8099/'];
  var ROBOT_URL = ROBOT_URLS[0];
  var LAPTOP_URL = 'http://127.0.0.1:8099/';

  // ------------------------------------------------------------------ helpers

  function api(path, parameters) {
    var options = {cache: 'no-store'};
    if (parameters) {
      options.method = 'POST';
      options.headers = {'Content-Type': 'application/x-www-form-urlencoded'};
      options.body = new URLSearchParams(parameters).toString();
    }
    return fetch(path, options).then(function (response) {
      var type = response.headers.get('Content-Type') || '';
      var body = type.indexOf('json') >= 0 ? response.json() : response.text();
      return body.then(function (data) {
        if (!response.ok) {
          throw new Error((data && data.error) || response.statusText);
        }
        return data;
      });
    });
  }

  var toastTimer = null;
  function toast(message, bad) {
    var element = $('toast');
    element.textContent = message;
    element.className = 'toast show' + (bad ? ' bad' : '');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(function () { element.className = 'toast'; }, 2600);
  }

  function copyText(text) {
    if (navigator.clipboard && window.isSecureContext) {
      return navigator.clipboard.writeText(text).then(function () { return true; }, function () { return fallbackCopy(text); });
    }
    return Promise.resolve(fallbackCopy(text));
  }

  function fallbackCopy(text) {
    var area = document.createElement('textarea');
    area.value = text;
    area.style.position = 'fixed';
    area.style.opacity = '0';
    document.body.appendChild(area);
    area.select();
    var ok = false;
    try {
      ok = document.execCommand('copy');
    } catch (error) {
      ok = false;
    }
    document.body.removeChild(area);
    return ok;
  }

  function formatNumber(value) {
    if (typeof value !== 'number' || !isFinite(value)) {
      return String(value);
    }
    var size = Math.abs(value);
    if (size < 1e-6) {
      return '0';
    }
    if (size < 0.001 || size >= 1e6) {
      return value.toExponential(2);
    }
    if (Number.isInteger(value)) {
      return String(value);
    }
    return value.toFixed(size < 1 ? 4 : size < 100 ? 2 : 1);
  }

  function cleanNumber(value) {
    return Number(value.toPrecision(12));
  }

  function axisLabel(value) {
    var size = Math.abs(value);
    if (size !== 0 && (size < 0.001 || size >= 1e5)) {
      return value.toExponential(1);
    }
    return String(Number(value.toPrecision(6)));
  }

  /** brakingDeceleration -> braking deceleration (the exact name stays in the tooltip). */
  function prettyLabel(text) {
    if (/\s/.test(text)) {
      return text;
    }
    return text.replace(/([a-z0-9])([A-Z])/g, '$1 $2').replace(/([A-Z]+)([A-Z][a-z])/g, '$1 $2').toLowerCase();
  }

  // ------------------------------------------------------------------ header

  var header = {opMode: '', state: 'IDLE'};
  var connection = {state: 'connecting'};
  var isLaptop = ['127.0.0.1', 'localhost'].indexOf(window.location.hostname) >= 0;

  function setConnection(state) {
    connection.state = state;
    $('connDot').className = 'dot' + (state === 'live' ? ' live' : state === 'offline' ? '' : ' wait');
    $('connText').textContent = state;
    if (typeof renderBaymaxButton === 'function') {
      renderBaymaxButton();
    }
  }

  function setOpMode(name, state) {
    var wasRunning = header.state === 'RUNNING';
    header.opMode = name || '';
    header.state = state || 'IDLE';
    if (wasRunning && header.state !== 'RUNNING' && planner && planner.failed) {
      planChanged();
    }
    $('opName').textContent = header.opMode || 'no OpMode';
    var badge = $('opState');
    badge.textContent = header.state;
    badge.className = 'badge ' + header.state.toLowerCase();
  }

  function setUpSource() {
    var badge = $('sourceBadge');
    var button = $('sourceButton');
    if (isLaptop) {
      badge.textContent = 'Laptop';
      badge.title = 'This dashboard runs on this computer. Live robot data needs the robot Wi-Fi.';
      badge.className = 'source laptop';
      button.textContent = 'Open robot dashboard';
      button.title = ROBOT_URL;
      button.classList.remove('hidden');
      button.addEventListener('click', function () {
        var back = encodeURIComponent(window.location.origin + '/');
        window.location.href = ROBOT_URL + (query.get('app') === '1' ? '?app=1&back=' + back : '');
      });
      $('saveButton').textContent = 'Save on laptop';
      $('liveHint').textContent = 'Laptop mode: values you change here only feed the planner. Open the robot dashboard to tune the robot.';
      watchForRobot(badge, button);
    } else {
      badge.textContent = 'Robot';
      badge.className = 'source robot';
      if (query.get('app') === '1') {
        button.textContent = 'Back to laptop planner';
        button.classList.remove('hidden');
        button.addEventListener('click', function () {
          var back = query.get('back');
          var laptop = back && /^http:\/\/(127\.0\.0\.1|localhost):\d+\/$/.test(back) ? back : LAPTOP_URL;
          window.location.href = laptop + '?tab=planner&app=1';
        });
      }
    }
  }

  /**
   * Image loads work across origins, so the laptop page can see the robot without any server change.
   * One probe at a time; it tries each robot address in turn until one answers.
   */
  function watchForRobot(badge, button) {
    var extra = query.get('robot');
    var candidates = (extra ? [extra.replace(/\/?$/, '/')] : []).concat(ROBOT_URLS);
    var index = 0;
    var found = null;
    function show(url) {
      found = url;
      if (url) {
        ROBOT_URL = url;
      }
      badge.textContent = url ? 'Laptop \u00b7 robot found' : 'Laptop';
      badge.title = url ? 'Robot dashboard at ' + url : 'This dashboard runs on this computer. Live robot data needs the robot Wi-Fi.';
      badge.classList.toggle('found', !!url);
      button.classList.toggle('primary', !!url);
      button.classList.toggle('ghost', !url);
      button.title = ROBOT_URL;
      if (url) {
        toast('Robot found at ' + url.replace('http://', '').replace(/\/$/, ''));
      }
    }
    function probe() {
      if (document.hidden) {
        setTimeout(probe, 3000);
        return;
      }
      var url = found || candidates[index];
      var picture = new Image();
      var answered = false;
      function finish(reachable) {
        if (answered) {
          return;
        }
        answered = true;
        picture.onload = picture.onerror = null;
        if (reachable && found !== url) {
          show(url);
        } else if (!reachable) {
          if (found === url) {
            show(null);
          }
          index = (index + 1) % candidates.length;
        }
        setTimeout(probe, reachable ? 6000 : 2500);
      }
      picture.onload = function () { finish(true); };
      picture.onerror = function () { finish(false); };
      picture.src = url + 'favicon.svg?probe=' + Date.now();
    }
    probe();
  }

  var currentTab = 'live';
  var TAB_VIEWS = {live: 'liveView', planner: 'plannerView', paths: 'pathsView', logs: 'logsView', practice: 'practiceView',
    hardware: 'hardwareView', tests: 'testsView'};
  var TAB_BUTTONS = {live: 'tabLive', planner: 'tabPlanner', paths: 'tabPaths', logs: 'tabLogs', practice: 'tabPractice',
    hardware: 'tabHardware', tests: 'tabTests'};

  function currentView() {
    return {live: liveView, planner: planView, paths: visView, logs: logView, practice: practiceView}[currentTab];
  }

  function showTab(name) {
    if (!TAB_VIEWS[name]) {
      name = 'live';
    }
    currentTab = name;
    Object.keys(TAB_VIEWS).forEach(function (tab) {
      $(TAB_BUTTONS[tab]).classList.toggle('active', tab === name);
      $(TAB_VIEWS[tab]).classList.toggle('hidden', tab !== name);
    });
    localStorage.setItem('baygo.tab', name);
    if (name === 'planner') {
      resizeView(planView);
      resizeTimeline();
      if (!planner.plan) {
        requestPlan();
      }
    } else if (name === 'paths') {
      resizeView(visView);
      if (vis.available && !vis.result) {
        simulateSoon(0);
      }
    } else if (name === 'logs') {
      resizeView(logView);
      if (!logs.listed) {
        refreshLogs();
      }
    } else if (name === 'practice') {
      resizeView(practiceView);
      updatePadStatus();
      renderPracticeHud();
    } else if (name === 'hardware') {
      loadHardware();
    } else if (name === 'tests') {
      loadTests();
    } else {
      resizeView(liveView);
    }
    scheduleDraw();
  }

  // ------------------------------------------------------------------ tuning

  var tuning = {items: new Map(), rows: new Map(), groups: new Map(), version: -1, signature: '', savedCount: 0, storage: ''};
  var openGroups = JSON.parse(localStorage.getItem('baygo.openGroups') || '{}');

  function loadState() {
    return api('/api/state').then(applyState).catch(function () { /* the stream reconnects */ });
  }

  function applyState(state) {
    setOpMode(state.opMode, state.state);
    var info = state.tuning;
    tuning.version = info.version;
    tuning.savedCount = info.savedCount;
    tuning.storage = info.storage;
    var signature = info.items.map(function (item) { return item.id; }).join('|') + JSON.stringify(info.sections || []);
    if (signature !== tuning.signature) {
      tuning.signature = signature;
      tuning.items = new Map(info.items.map(function (item) { return [item.id, item]; }));
      buildGroups(info.items, info.sections || []);
    } else {
      info.items.forEach(function (item) { updateItem(item, false); });
    }
    updateSavedInfo();
  }

  /** A heading over a section of groups (Drive, Mechanisms, ...), set with BaygoDashboard.section(...). */
  function addSectionTitle(root, title) {
    var heading = document.createElement('div');
    heading.className = 'section-title';
    heading.textContent = title;
    root.appendChild(heading);
  }

  function buildGroups(items, sections) {
    var root = $('groups');
    root.innerHTML = '';
    tuning.rows.clear();
    tuning.groups.clear();
    var tops = [];
    items.forEach(function (item) {
      var top = item.group.split('/')[0] || 'General';
      if (tops.indexOf(top) < 0) {
        tops.push(top);
      }
    });
    var placed = {};
    (sections || []).forEach(function (section) {
      var members = (section.groups || []).filter(function (name) { return tops.indexOf(name) >= 0 && !placed[name]; });
      if (!members.length) {
        return;
      }
      addSectionTitle(root, section.title);
      members.forEach(function (name) {
        placed[name] = true;
        createGroup(root, name);
      });
    });
    var rest = tops.filter(function (name) { return !placed[name]; });
    if (rest.length && Object.keys(placed).length) {
      addSectionTitle(root, 'More');
    }
    rest.forEach(function (name) { createGroup(root, name); });
    items.forEach(function (item) {
      var parts = item.group.split('/');
      var top = parts[0] || 'General';
      var group = tuning.groups.get(top) || createGroup(root, top);
      // The group's own values first (motor model, gearing, limits), then each part under its title.
      var container = group.main;
      if (parts.length > 1) {
        var subName = parts.slice(1).join(' / ');
        container = group.subs.get(subName);
        if (!container) {
          container = document.createElement('div');
          var title = document.createElement('div');
          title.className = 'subgroup-title';
          title.textContent = subName;
          container.appendChild(title);
          group.body.appendChild(container);
          group.subs.set(subName, container);
        }
      }
      container.appendChild(createRow(item));
      group.count++;
      group.counter.textContent = group.count + ' values';
    });
    tuning.groups.forEach(updateGroupFlag);
    filterRows();
  }

  function createGroup(root, name) {
    var details = document.createElement('details');
    details.className = 'group';
    details.open = openGroups[name] !== undefined ? openGroups[name] : tuning.groups.size === 0;
    var summary = document.createElement('summary');
    var title = document.createElement('span');
    title.textContent = name;
    var flag = document.createElement('span');
    flag.className = 'group-changed';
    var counter = document.createElement('span');
    counter.className = 'group-count';
    summary.appendChild(title);
    summary.appendChild(flag);
    summary.appendChild(counter);
    details.appendChild(summary);
    var body = document.createElement('div');
    details.appendChild(body);
    var main = document.createElement('div');
    main.className = 'group-main';
    body.appendChild(main);
    details.addEventListener('toggle', function () {
      openGroups[name] = details.open;
      localStorage.setItem('baygo.openGroups', JSON.stringify(openGroups));
    });
    root.appendChild(details);
    var group = {element: details, body: body, main: main, subs: new Map(), counter: counter, count: 0, name: name};
    tuning.groups.set(name, group);
    return group;
  }

  function createRow(item) {
    var row = document.createElement('div');
    row.className = 'row';
    var label = document.createElement('label');
    label.textContent = prettyLabel(item.label) + (item.degrees ? ' (deg)' : '');
    row.appendChild(label);

    var control = document.createElement('div');
    control.className = 'control';
    var input;
    if (item.type === 'BOOLEAN') {
      var toggle = document.createElement('label');
      toggle.className = 'switch';
      input = document.createElement('input');
      input.type = 'checkbox';
      toggle.appendChild(input);
      toggle.appendChild(document.createElement('span'));
      control.appendChild(toggle);
      input.addEventListener('change', function () { commit(row, input.checked ? 'true' : 'false'); });
    } else if (item.type === 'CHOICE') {
      input = document.createElement('select');
      (item.choices || []).forEach(function (choice, index) {
        var option = document.createElement('option');
        option.value = choice;
        option.textContent = (item.choiceLabels && item.choiceLabels[index]) || choice;
        option.title = choice;
        input.appendChild(option);
      });
      control.appendChild(input);
      input.addEventListener('change', function () { commit(row, input.value); });
    } else {
      input = document.createElement('input');
      input.type = 'text';
      input.spellcheck = false;
      input.autocomplete = 'off';
      if (item.type !== 'TEXT') {
        input.inputMode = 'decimal';
        var minus = document.createElement('button');
        minus.className = 'step';
        minus.textContent = '\u2212';
        minus.addEventListener('click', function (event) { nudge(row, -1, event); });
        var plus = document.createElement('button');
        plus.className = 'step';
        plus.textContent = '+';
        plus.addEventListener('click', function (event) { nudge(row, 1, event); });
        control.appendChild(minus);
        control.appendChild(input);
        control.appendChild(plus);
      } else {
        input.style.width = '160px';
        input.style.textAlign = 'start';
        control.appendChild(input);
      }
      input.addEventListener('keydown', function (event) {
        if (event.key === 'Enter') {
          event.preventDefault();
          commit(row, input.value);
        } else if (event.key === 'Escape') {
          input.value = row.item.value;
          input.blur();
        } else if ((event.key === 'ArrowUp' || event.key === 'ArrowDown') && item.type !== 'TEXT') {
          event.preventDefault();
          nudge(row, event.key === 'ArrowUp' ? 1 : -1, event);
        }
      });
      input.addEventListener('blur', function () {
        if (input.value !== row.item.value) {
          commit(row, input.value);
        }
      });
    }
    row.appendChild(control);

    var flags = document.createElement('div');
    flags.className = 'flags';
    var saved = document.createElement('span');
    saved.className = 'flag saved';
    saved.textContent = 'saved';
    var init = document.createElement('span');
    init.className = 'flag init';
    init.textContent = 'INIT';
    init.title = 'Read when the OpMode starts: restart it to use the new value';
    flags.appendChild(saved);
    flags.appendChild(init);
    row.appendChild(flags);

    var reset = document.createElement('button');
    reset.className = 'reset ghost';
    reset.textContent = '\u21BA';
    reset.addEventListener('click', function () {
      api('/api/reset', {id: row.item.id}).then(applyState).then(function () { flash(row); });
    });
    row.appendChild(reset);

    row.input = input;
    row.label = label;
    row.resetButton = reset;
    row.item = item;
    tuning.rows.set(item.id, row);
    updateRow(row, item, true);
    return row;
  }

  function updateRow(row, item, force) {
    row.item = item;
    var input = row.input;
    if (force || document.activeElement !== input) {
      if (item.type === 'BOOLEAN') {
        input.checked = item.value === 'true';
      } else {
        input.value = item.value;
      }
      input.classList.remove('error');
    }
    row.classList.toggle('changed', !!item.changed);
    row.classList.toggle('is-saved', !!item.saved);
    row.classList.toggle('not-live', !item.live);
    row.label.title = (item.help ? item.help + '\n' : '') + item.id + '\ncode: ' + item.default
      + (item.min !== undefined ? '\nmin ' + item.min : '') + (item.max !== undefined ? '  max ' + item.max : '');
    row.resetButton.title = 'Back to the code value (' + item.default + ')';
  }

  function updateItem(item, force) {
    tuning.items.set(item.id, item);
    var row = tuning.rows.get(item.id);
    if (row) {
      updateRow(row, item, force);
      var group = tuning.groups.get(item.group.split('/')[0] || 'General');
      if (group) {
        updateGroupFlag(group);
      }
    }
  }

  function updateGroupFlag(group) {
    var changed = false;
    tuning.rows.forEach(function (row) {
      if ((row.item.group.split('/')[0] || 'General') === group.name && row.item.changed) {
        changed = true;
      }
    });
    group.element.classList.toggle('has-changes', changed);
  }

  function stepFor(item, value) {
    if (item.step) {
      return item.step;
    }
    if (item.type === 'INTEGER') {
      return 1;
    }
    var size = Math.abs(value);
    if (size === 0) {
      return 0.01;
    }
    return Math.pow(10, Math.floor(Math.log10(size)) - 1);
  }

  var nudgeTimers = new Map();
  function nudge(row, direction, event) {
    var item = row.item;
    var current = parseFloat(row.input.value);
    if (isNaN(current)) {
      current = parseFloat(item.value) || 0;
    }
    var step = stepFor(item, current);
    if (event && event.shiftKey) {
      step *= 10;
    }
    if (event && event.altKey) {
      step /= 10;
    }
    var next = current + direction * step;
    if (item.type === 'INTEGER') {
      next = Math.round(next);
    }
    if (item.min !== undefined) {
      next = Math.max(item.min, next);
    }
    if (item.max !== undefined) {
      next = Math.min(item.max, next);
    }
    row.input.value = String(cleanNumber(next));
    clearTimeout(nudgeTimers.get(row));
    nudgeTimers.set(row, setTimeout(function () { commit(row, row.input.value); }, 140));
  }

  function commit(row, text) {
    var item = row.item;
    if (String(text).trim() === String(item.value)) {
      return;
    }
    api('/api/set', {id: item.id, value: text}).then(function (reply) {
      tuning.version = reply.version;
      updateItem(reply.item, true);
      flash(row);
      planChanged();
    }).catch(function (error) {
      row.input.classList.add('error');
      toast(error.message, true);
      setTimeout(function () { updateRow(row, row.item, true); }, 1200);
    });
  }

  function flash(row) {
    row.input.classList.remove('flash');
    void row.input.offsetWidth;
    row.input.classList.add('flash');
  }

  function filterRows() {
    var text = $('search').value.trim().toLowerCase();
    tuning.groups.forEach(function (group) {
      var visible = 0;
      group.body.querySelectorAll('.row').forEach(function (row) {
        var haystack = (row.item.id + ' ' + row.item.label + ' ' + prettyLabel(row.item.label) + ' ' + (row.item.help || '')).toLowerCase();
        var match = !text || haystack.indexOf(text) >= 0;
        row.classList.toggle('hidden', !match);
        if (match) {
          visible++;
        }
      });
      group.element.style.display = visible ? '' : 'none';
      if (text && visible) {
        group.element.open = true;
      }
    });
  }

  function updateSavedInfo() {
    var info = $('savedInfo');
    info.innerHTML = '';
    var text = document.createElement('span');
    text.textContent = tuning.savedCount
      ? tuning.savedCount + ' values saved on the ' + (isLaptop ? 'laptop' : 'robot')
      : 'Nothing saved: the code values are used.';
    info.appendChild(text);
    if (tuning.savedCount) {
      var link = document.createElement('a');
      link.textContent = 'Forget saved';
      link.addEventListener('click', function () {
        if (confirm('Delete the saved values and go back to the code values?')) {
          api('/api/forget', {}).then(applyState).then(planChanged);
        }
      });
      info.appendChild(link);
    }
    if (tuning.storage) {
      info.title = tuning.storage;
    }
  }

  // ------------------------------------------------------------------ field drawing (live and planner)

  var fieldData = {shapes: [], version: -1, size: 144, hasImage: false};

  /** The field changed (new shapes or a picture arrived): every view draws it again. */
  function clearFieldBackgrounds() {
    [liveView, planView, visView, logView, practiceView].forEach(function (view) {
      if (view) {
        view.background = null;
      }
    });
  }

  /** Field pictures load once; the field is drawn again when one arrives. */
  var fieldImages = {};
  function fieldImage(src) {
    var entry = fieldImages[src];
    if (!entry) {
      entry = fieldImages[src] = {picture: new Image(), ready: false};
      entry.picture.onload = function () {
        entry.ready = true;
        clearFieldBackgrounds();
        scheduleDraw();
      };
      entry.picture.src = src;
    }
    return entry.ready ? entry.picture : null;
  }
  var liveView = {canvas: $('fieldCanvas'), wrap: $('fieldWrap'), pixels: 0, ratio: 1, margin: 14, background: null};
  var planView = {canvas: $('planCanvas'), wrap: $('planFieldWrap'), pixels: 0, ratio: 1, margin: 14, background: null};

  function loadField() {
    return api('/api/field').then(function (data) {
      fieldData.shapes = data.shapes || [];
      fieldData.hasImage = fieldData.shapes.some(function (shape) { return shape.t === 'image'; });
      fieldData.version = data.version;
      fieldData.size = data.size || 144;
      clearFieldBackgrounds();
      scheduleDraw();
    }).catch(function () { /* retried on the next packet */ });
  }

  function resizeView(view) {
    var wrap = view.wrap;
    if (!wrap.clientWidth) {
      return;
    }
    var size = Math.floor(Math.min(wrap.clientWidth, wrap.clientHeight || wrap.clientWidth));
    if (size < 120) {
      size = Math.max(120, Math.min(wrap.clientWidth, 640));
    }
    var ratio = window.devicePixelRatio || 1;
    view.canvas.style.width = size + 'px';
    view.canvas.style.height = size + 'px';
    view.canvas.width = Math.round(size * ratio);
    view.canvas.height = Math.round(size * ratio);
    view.pixels = size;
    view.ratio = ratio;
    view.background = null;
  }

  function viewScale(view) {
    return (view.pixels - 2 * view.margin) / fieldData.size;
  }

  /**
   * A view can show the field turned by quarter turns (view.turn, counter-clockwise): the practice
   * view turns it so your alliance wall is at the bottom, like standing at the driver station.
   */
  function turnPoint(view, x, y) {
    var size = fieldData.size;
    switch (view.turn || 0) {
      case 1:
        return [size - y, x];
      case 2:
        return [size - x, size - y];
      case 3:
        return [y, size - x];
      default:
        return [x, y];
    }
  }

  function unturnPoint(view, u, v) {
    var size = fieldData.size;
    switch (view.turn || 0) {
      case 1:
        return [v, size - u];
      case 2:
        return [size - u, size - v];
      case 3:
        return [size - v, u];
      default:
        return [u, v];
    }
  }

  function toScreen(view, x, y) {
    var scale = viewScale(view);
    var point = turnPoint(view, x, y);
    return [view.margin + point[0] * scale, view.pixels - view.margin - point[1] * scale];
  }

  function toField(view, screenX, screenY) {
    var scale = viewScale(view);
    return unturnPoint(view, (screenX - view.margin) / scale, (view.pixels - view.margin - screenY) / scale);
  }

  function pointerField(view, event) {
    var rect = view.canvas.getBoundingClientRect();
    return toField(view, event.clientX - rect.left, event.clientY - rect.top);
  }

  function drawShape(context, shape, view) {
    var scale = viewScale(view);
    context.save();
    if (shape.alpha !== undefined) {
      context.globalAlpha = shape.alpha;
    }
    context.lineWidth = Math.max(1, (shape.lw || 0.3) * scale);
    context.strokeStyle = shape.stroke || 'transparent';
    context.fillStyle = shape.fill || 'transparent';
    context.setLineDash(shape.dash ? [Math.max(3, scale * 1.6), Math.max(3, scale * 1.3)] : []);
    var point;
    var points = shape.pts || [];
    switch (shape.t) {
      case 'rect':
        point = toScreen(view, shape.x, shape.y);
        var corner = toScreen(view, shape.x + shape.w, shape.y + shape.h);
        var rectLeft = Math.min(point[0], corner[0]);
        var rectTop = Math.min(point[1], corner[1]);
        var rectWidth = Math.abs(corner[0] - point[0]);
        var rectHeight = Math.abs(corner[1] - point[1]);
        if (shape.fill) {
          context.fillRect(rectLeft, rectTop, rectWidth, rectHeight);
        }
        if (shape.stroke) {
          context.strokeRect(rectLeft, rectTop, rectWidth, rectHeight);
        }
        break;
      case 'circle':
        point = toScreen(view, shape.x, shape.y);
        context.beginPath();
        context.arc(point[0], point[1], Math.max(1.5, shape.r * scale), 0, Math.PI * 2);
        if (shape.fill) {
          context.fill();
        }
        if (shape.stroke) {
          context.stroke();
        }
        break;
      case 'line':
      case 'path':
      case 'poly':
        if (points.length < 4) {
          break;
        }
        tracePoints(context, view, points);
        if (shape.t === 'poly') {
          context.closePath();
          if (shape.fill) {
            context.fill();
          }
        }
        context.lineJoin = 'round';
        context.lineCap = 'round';
        if (shape.stroke) {
          if (fieldData.hasImage) {
            strokeWithEdge(context);
          } else {
            context.stroke();
          }
        }
        break;
      case 'robot':
        drawRobot(context, view, shape.x, shape.y, shape.h, shape.s || 18, shape.fill, shape.stroke, scale);
        break;
      case 'image':
        var picture = fieldImage(shape.src);
        if (picture) {
          point = toScreen(view, shape.x + shape.w / 2, shape.y + shape.h / 2);
          context.translate(point[0], point[1]);
          context.rotate(-(view.turn || 0) * Math.PI / 2);
          context.imageSmoothingEnabled = true;
          context.imageSmoothingQuality = 'high';
          context.drawImage(picture, -shape.w * scale / 2, -shape.h * scale / 2, shape.w * scale, shape.h * scale);
        }
        break;
      case 'text':
        point = toScreen(view, shape.x, shape.y);
        context.fillStyle = shape.fill || '#94a3b8';
        context.font = '600 ' + Math.max(9, (shape.size || 3) * scale) + 'px system-ui, Segoe UI, sans-serif';
        context.textAlign = 'center';
        context.textBaseline = 'middle';
        context.fillText(shape.text, point[0], point[1]);
        break;
    }
    context.restore();
  }

  /** Strokes the current path with a thin dark edge under it, for lines drawn over the field map. */
  function strokeWithEdge(context) {
    var color = context.strokeStyle;
    var width = context.lineWidth;
    context.save();
    context.strokeStyle = 'rgba(24, 24, 26, 0.6)';
    context.lineWidth = width + 2.5;
    context.stroke();
    context.restore();
    context.strokeStyle = color;
    context.lineWidth = width;
    context.stroke();
  }

  function tracePoints(context, view, points) {
    context.beginPath();
    for (var i = 0; i < points.length; i += 2) {
      var point = toScreen(view, points[i], points[i + 1]);
      if (i === 0) {
        context.moveTo(point[0], point[1]);
      } else {
        context.lineTo(point[0], point[1]);
      }
    }
  }

  /**
   * Robot square with its front marked; fill null draws an outline only. Our robot (BAYMAX yellow)
   * gets BAYMAX's face looking forward, and red armor while the KARATE chip is in.
   */
  function drawRobot(context, view, x, y, heading, size, fill, stroke, scale) {
    var center = toScreen(view, x, y);
    var half = size * scale / 2;
    var ours = !!fill && fill.toUpperCase() === '#F2C230';
    var face = ours && baymax.face;
    context.save();
    context.translate(center[0], center[1]);
    context.rotate(-(heading + (view.turn || 0) * Math.PI / 2));
    if (ours && (view === liveView || view === practiceView) && baymax.chip === 'KARATE') {
      context.save();
      context.lineWidth = Math.max(2.5, scale * 0.9);
      context.strokeStyle = '#D1242A';
      context.shadowColor = 'rgba(209, 36, 42, 0.7)';
      context.shadowBlur = 12;
      roundRect(context, -half * 1.22, -half * 1.22, half * 2.44, half * 2.44, half * 0.34);
      context.stroke();
      context.restore();
    }
    if (fill) {
      context.shadowColor = 'rgba(0, 0, 0, 0.45)';
      context.shadowBlur = 10;
      context.fillStyle = fill;
      context.globalAlpha = context.globalAlpha * 0.92;
      roundRect(context, -half, -half, half * 2, half * 2, half * 0.22);
      context.fill();
      context.shadowBlur = 0;
      context.globalAlpha = 1;
    } else {
      roundRect(context, -half, -half, half * 2, half * 2, half * 0.22);
    }
    context.lineWidth = Math.max(1.5, scale * 0.35);
    context.strokeStyle = stroke || '#18181A';
    context.stroke();
    context.setLineDash([]);
    if (face) {
      // BAYMAX's face: two dots joined by a line, near the front edge, looking where the robot drives.
      var eyeX = half * 0.5;
      var spread = half * 0.42;
      var eyeSize = Math.max(1.6, half * 0.14);
      context.fillStyle = '#18181A';
      context.lineWidth = Math.max(1, half * 0.06);
      context.beginPath();
      context.moveTo(eyeX, -spread);
      context.lineTo(eyeX, spread);
      context.stroke();
      [-spread, spread].forEach(function (eyeY) {
        context.beginPath();
        context.arc(eyeX, eyeY, eyeSize, 0, Math.PI * 2);
        context.fill();
      });
    } else {
      context.beginPath();
      context.moveTo(0, 0);
      context.lineTo(half * 1.05, 0);
      context.stroke();
    }
    context.beginPath();
    context.moveTo(half * 1.05, -half * 0.32);
    context.lineTo(half * 1.55, 0);
    context.lineTo(half * 1.05, half * 0.32);
    context.closePath();
    context.fillStyle = stroke || '#18181A';
    context.fill();
    context.restore();
  }

  function roundRect(context, x, y, width, height, radius) {
    context.beginPath();
    context.moveTo(x + radius, y);
    context.lineTo(x + width - radius, y);
    context.quadraticCurveTo(x + width, y, x + width, y + radius);
    context.lineTo(x + width, y + height - radius);
    context.quadraticCurveTo(x + width, y + height, x + width - radius, y + height);
    context.lineTo(x + radius, y + height);
    context.quadraticCurveTo(x, y + height, x, y + height - radius);
    context.lineTo(x, y + radius);
    context.quadraticCurveTo(x, y, x + radius, y);
    context.closePath();
  }

  function renderBackground(view) {
    var canvas = document.createElement('canvas');
    canvas.width = Math.round(view.pixels * view.ratio);
    canvas.height = Math.round(view.pixels * view.ratio);
    var context = canvas.getContext('2d');
    context.scale(view.ratio, view.ratio);
    var corner = toScreen(view, 0, fieldData.size);
    var side = fieldData.size * viewScale(view);
    context.fillStyle = '#1F1F22';
    roundRect(context, corner[0] - 6, corner[1] - 6, side + 12, side + 12, 10);
    context.fill();
    context.fillStyle = '#27272B';
    context.fillRect(corner[0], corner[1], side, side);
    fieldData.shapes.forEach(function (shape) { drawShape(context, shape, view); });
    if (!fieldData.hasImage) {
      context.strokeStyle = '#475569';
      context.lineWidth = 2;
      context.strokeRect(corner[0], corner[1], side, side);
    }
    view.background = canvas;
  }

  /** Clears a view, draws the field and returns a context in CSS pixels. */
  function beginView(view) {
    var context = view.canvas.getContext('2d');
    if (!view.pixels) {
      return null;
    }
    if (!view.background) {
      renderBackground(view);
    }
    context.setTransform(1, 0, 0, 1, 0, 0);
    context.clearRect(0, 0, view.canvas.width, view.canvas.height);
    context.drawImage(view.background, 0, 0);
    context.setTransform(view.ratio, 0, 0, view.ratio, 0, 0);
    return context;
  }

  // ------------------------------------------------------------------ live field

  var liveLayers = {};

  function drawLiveField() {
    var context = beginView(liveView);
    if (!context) {
      return;
    }
    var order = Object.keys(liveLayers).filter(function (name) { return name !== 'path' && name !== 'robot'; });
    if (liveLayers.path) {
      order.push('path');
    }
    if (liveLayers.robot) {
      order.push('robot');
    }
    order.forEach(function (name) {
      (liveLayers[name] || []).forEach(function (shape) { drawShape(context, shape, liveView); });
    });
  }

  // ------------------------------------------------------------------ graph

  var COLORS = ['#F2C230', '#38bdf8', '#f472b6', '#34d399', '#a78bfa', '#fb7185', '#facc15', '#60a5fa'];
  var PRESETS = [
    {name: 'Follower', keys: ['follower/translationalError', 'follower/headingError', 'follower/driveError']},
    {name: 'Speed', keys: ['robot/speed', 'robot/turnRate']},
    {name: 'Flywheel', keys: ['flywheel/rpm', 'flywheel/target']},
    {name: 'Turret', keys: ['turret/angle', 'turret/target']},
    {name: 'Loop', keys: ['loop/ms']}
  ];
  var graphFromUrl = query.get('graph');
  var graph = {
    selected: graphFromUrl ? graphFromUrl.split(',') : JSON.parse(localStorage.getItem('baygo.graph') || '["follower/translationalError","follower/headingError"]'),
    series: new Map(),
    paused: false,
    seconds: 10,
    now: 0
  };

  function saveGraphSelection() {
    localStorage.setItem('baygo.graph', JSON.stringify(graph.selected));
    renderLegend();
    markTelemetrySelection();
    loadHistory(graph.selected);
    scheduleDraw();
  }

  function loadHistory(keys) {
    if (!keys.length) {
      return;
    }
    api('/api/history?keys=' + encodeURIComponent(keys.join(','))).then(function (data) {
      Object.keys(data.series || {}).forEach(function (key) {
        var recorded = data.series[key];
        var live = graph.series.get(key) || [];
        var lastRecorded = recorded.length ? recorded[recorded.length - 1][0] : -Infinity;
        graph.series.set(key, recorded.concat(live.filter(function (sample) { return sample[0] > lastRecorded; })));
      });
      if (typeof data.time === 'number' && data.time > graph.now) {
        graph.now = data.time;
      }
      updateLegendValues();
      scheduleDraw();
    }).catch(function () { /* the live stream fills the graph anyway */ });
  }

  function toggleGraphKey(key) {
    var index = graph.selected.indexOf(key);
    if (index >= 0) {
      graph.selected.splice(index, 1);
    } else {
      graph.selected.push(key);
      if (graph.selected.length > COLORS.length) {
        graph.selected.shift();
      }
    }
    saveGraphSelection();
  }

  function addSamples(time, values) {
    Object.keys(values).forEach(function (key) {
      var value = values[key];
      if (typeof value !== 'number' || !isFinite(value)) {
        return;
      }
      var series = graph.series.get(key);
      if (!series) {
        series = [];
        graph.series.set(key, series);
      }
      series.push([time, value]);
      while (series.length && series[0][0] < time - 31) {
        series.shift();
      }
    });
    graph.now = time;
  }

  function niceStep(range) {
    var raw = range / 5;
    var power = Math.pow(10, Math.floor(Math.log10(raw)));
    var unit = raw / power;
    return (unit < 1.5 ? 1 : unit < 3 ? 2 : unit < 7 ? 5 : 10) * power;
  }

  function prepareCanvas(canvas) {
    var width = canvas.clientWidth;
    var height = canvas.clientHeight;
    if (!width || !height) {
      return null;
    }
    var ratio = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    var context = canvas.getContext('2d');
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.clearRect(0, 0, width, height);
    return {context: context, width: width, height: height};
  }

  function drawGraph() {
    var prepared = prepareCanvas($('graphCanvas'));
    if (!prepared) {
      return;
    }
    var context = prepared.context;
    var width = prepared.width;
    var height = prepared.height;
    var left = 52;
    var right = 10;
    var top = 8;
    var bottom = 22;
    var plotWidth = width - left - right;
    var plotHeight = height - top - bottom;
    var end = graph.now;
    var start = end - graph.seconds;
    var minimum = Infinity;
    var maximum = -Infinity;
    graph.selected.forEach(function (key) {
      (graph.series.get(key) || []).forEach(function (sample) {
        if (sample[0] >= start) {
          minimum = Math.min(minimum, sample[1]);
          maximum = Math.max(maximum, sample[1]);
        }
      });
    });
    context.font = '11px ui-monospace, Consolas, monospace';
    context.fillStyle = '#64748b';
    if (!isFinite(minimum)) {
      context.textAlign = 'center';
      context.fillText('Click numbers in Telemetry to graph them', width / 2, height / 2);
      return;
    }
    if (minimum === maximum) {
      minimum -= 1;
      maximum += 1;
    }
    var padding = (maximum - minimum) * 0.08;
    minimum -= padding;
    maximum += padding;
    var y = function (value) { return top + plotHeight - (value - minimum) / (maximum - minimum) * plotHeight; };
    var x = function (time) { return left + (time - start) / graph.seconds * plotWidth; };
    var step = niceStep(maximum - minimum);
    context.strokeStyle = 'rgba(148, 163, 184, 0.12)';
    context.lineWidth = 1;
    context.textAlign = 'right';
    context.textBaseline = 'middle';
    for (var level = Math.ceil(minimum / step) * step; level <= maximum; level += step) {
      context.beginPath();
      context.moveTo(left, y(level));
      context.lineTo(width - right, y(level));
      context.stroke();
      context.fillText(axisLabel(cleanNumber(level)), left - 6, y(level));
    }
    if (minimum < 0 && maximum > 0) {
      context.strokeStyle = 'rgba(148, 163, 184, 0.35)';
      context.beginPath();
      context.moveTo(left, y(0));
      context.lineTo(width - right, y(0));
      context.stroke();
    }
    context.textAlign = 'center';
    context.textBaseline = 'top';
    var timeStep = graph.seconds <= 5 ? 1 : graph.seconds <= 10 ? 2 : 5;
    for (var ago = 0; ago <= graph.seconds; ago += timeStep) {
      context.fillText(ago === 0 ? 'now' : '-' + ago + 's', x(end - ago), height - bottom + 6);
    }
    context.save();
    context.beginPath();
    context.rect(left, top, plotWidth, plotHeight);
    context.clip();
    graph.selected.forEach(function (key, index) {
      var series = graph.series.get(key) || [];
      context.strokeStyle = COLORS[index % COLORS.length];
      context.lineWidth = 2;
      context.lineJoin = 'round';
      context.beginPath();
      var started = false;
      series.forEach(function (sample) {
        if (sample[0] < start - 0.5) {
          return;
        }
        if (!started) {
          context.moveTo(x(sample[0]), y(sample[1]));
          started = true;
        } else {
          context.lineTo(x(sample[0]), y(sample[1]));
        }
      });
      context.stroke();
    });
    context.restore();
  }

  function renderLegend() {
    var legend = $('legend');
    legend.innerHTML = '';
    graph.selected.forEach(function (key, index) {
      var item = document.createElement('div');
      item.className = 'legend-item';
      item.title = 'remove';
      var swatch = document.createElement('span');
      swatch.className = 'swatch';
      swatch.style.background = COLORS[index % COLORS.length];
      var name = document.createElement('span');
      name.textContent = key;
      var value = document.createElement('span');
      value.className = 'val';
      value.dataset.key = key;
      item.appendChild(swatch);
      item.appendChild(name);
      item.appendChild(value);
      item.addEventListener('click', function () { toggleGraphKey(key); });
      legend.appendChild(item);
    });
    updateLegendValues();
  }

  function updateLegendValues() {
    document.querySelectorAll('.legend-item .val').forEach(function (element) {
      var series = graph.series.get(element.dataset.key);
      element.textContent = series && series.length ? formatNumber(series[series.length - 1][1]) : '-';
    });
  }

  function renderPresets() {
    var container = $('presets');
    PRESETS.forEach(function (preset) {
      var button = document.createElement('button');
      button.className = 'ghost';
      button.textContent = preset.name;
      button.addEventListener('click', function () {
        graph.selected = preset.keys.slice();
        saveGraphSelection();
      });
      container.appendChild(button);
    });
  }

  // ------------------------------------------------------------------ telemetry

  var telemetry = {values: null, rows: new Map(), keysSignature: ''};

  function updateValues(values) {
    telemetry.values = values;
    var container = $('values');
    var keys = Object.keys(values);
    var signature = keys.join('|');
    if (signature !== telemetry.keysSignature) {
      telemetry.keysSignature = signature;
      container.innerHTML = '';
      telemetry.rows.clear();
      if (!keys.length) {
        var empty = document.createElement('div');
        empty.className = 'empty';
        empty.textContent = isLaptop
          ? 'Laptop mode: no robot here. Use the Auto Planner, or open the robot dashboard.'
          : 'Start an OpMode to see its values here.';
        container.appendChild(empty);
        return;
      }
      var lastGroup = null;
      keys.forEach(function (key) {
        var slash = key.indexOf('/');
        var groupName = slash > 0 ? key.substring(0, slash) : '';
        if (groupName !== lastGroup) {
          lastGroup = groupName;
          if (groupName) {
            var title = document.createElement('div');
            title.className = 'vgroup';
            title.textContent = groupName;
            container.appendChild(title);
          }
        }
        var row = document.createElement('div');
        row.className = 'vrow';
        var name = document.createElement('span');
        name.className = 'vkey';
        name.textContent = slash > 0 ? key.substring(slash + 1) : key;
        name.title = key;
        var value = document.createElement('span');
        value.className = 'vval';
        value.addEventListener('click', function () {
          if (typeof telemetry.values[key] === 'number') {
            toggleGraphKey(key);
          }
        });
        row.appendChild(name);
        row.appendChild(value);
        container.appendChild(row);
        telemetry.rows.set(key, {row: row, value: value});
      });
      markTelemetrySelection();
    }
    keys.forEach(function (key) {
      var entry = telemetry.rows.get(key);
      var value = values[key];
      entry.value.textContent = typeof value === 'number' ? formatNumber(value) : String(value);
      entry.value.className = 'vval' + (typeof value === 'number' ? ' num' : '') + (value === true ? ' true' : value === false ? ' false' : '');
    });
  }

  function markTelemetrySelection() {
    telemetry.rows.forEach(function (entry, key) {
      entry.row.classList.toggle('graphed', graph.selected.indexOf(key) >= 0);
    });
  }

  var smoothedHz = 0;
  function onPacket(packet) {
    setOpMode(packet.opMode, packet.state);
    if (packet.fieldVersion !== fieldData.version) {
      fieldData.version = packet.fieldVersion;
      loadField();
    }
    var values = packet.values || {};
    updateValues(values);
    if (!graph.paused) {
      addSamples(packet.time, values);
    }
    liveLayers = packet.layers || {};
    renderNotices(packet);
    updateBaymax(packet);
    if (typeof values['loop/hz'] === 'number') {
      smoothedHz = smoothedHz ? smoothedHz * 0.8 + values['loop/hz'] * 0.2 : values['loop/hz'];
      $('loopHz').textContent = Math.round(smoothedHz);
    } else {
      $('loopHz').textContent = '-';
    }
    if (packet.log) {
      var log = $('log');
      var atBottom = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
      log.textContent = packet.log.join('\n');
      if (atBottom) {
        log.scrollTop = log.scrollHeight;
      }
    }
    updateLegendValues();
    scheduleDraw();
  }

  // ------------------------------------------------------------------ auto planner

  var KIND_COLORS = {DRIVE: '#475569', SHOOT: '#f59e0b', PICKUP: '#22c55e', WAIT_UNTIL: '#1f2937'};
  var SELECTS = {alliance: 'pAlliance', routine: 'pRoutine', start: 'pStart', partner: 'pPartner', partnerStart: 'pPartnerStart'};
  var planner = {available: false, choices: {}, plan: null, time: 0, playing: true, speed: 1, loop: true,
    lastFrame: 0, dragging: null, request: 0, timer: null, failed: false, error: ''};

  function initPlanner() {
    return api('/api/planner').then(function (info) {
      planner.available = !!info.available;
      $('tabPlanner').classList.toggle('hidden', !planner.available);
      if (!planner.available) {
        if (currentTab === 'planner') {
          showTab('live');
        }
        return;
      }
      var saved = JSON.parse(localStorage.getItem('baygo.plan') || '{}');
      Object.keys(SELECTS).forEach(function (key) {
        var select = $(SELECTS[key]);
        select.innerHTML = '';
        if (key === 'routine') {
          // Nothing is planned (and no path drawn) until a routine is chosen.
          var none = document.createElement('option');
          none.value = '';
          none.textContent = 'choose a routine\u2026';
          select.appendChild(none);
        }
        (info.options[key] || []).forEach(function (value) {
          var option = document.createElement('option');
          option.value = value;
          option.textContent = value.replace(/_/g, ' ');
          select.appendChild(option);
        });
        var wanted = key === 'routine' ? query.get(key) : query.get(key) || saved[key] || info.defaults[key];
        if (wanted && (info.options[key] || []).indexOf(wanted) >= 0) {
          select.value = wanted;
        }
        planner.choices[key] = select.value;
        select.addEventListener('change', function () {
          planner.choices[key] = select.value;
          localStorage.setItem('baygo.plan', JSON.stringify(planner.choices));
          planner.time = 0;
          requestPlan();
        });
      });
      if (currentTab === 'planner') {
        requestPlan();
      }
    }).catch(function () {
      $('tabPlanner').classList.add('hidden');
    });
  }

  function choicesQuery() {
    return Object.keys(planner.choices).map(function (key) {
      return encodeURIComponent(key) + '=' + encodeURIComponent(planner.choices[key]);
    }).join('&');
  }

  function requestPlan() {
    if (!planner.available) {
      return;
    }
    if (!planner.choices.routine) {
      planner.request++;
      planner.plan = null;
      planner.failed = false;
      planner.time = 0;
      $('planBusy').classList.add('hidden');
      $('planScore').innerHTML = '<span class="parts">Choose a routine for BAYMAX to plan the auto.</span>';
      $('planStats').innerHTML = '';
      $('planWarnings').innerHTML = '';
      $('planClock').textContent = '0.0 s';
      $('planNow').textContent = '';
      scheduleDraw();
      return;
    }
    var request = ++planner.request;
    $('planBusy').classList.remove('hidden');
    api('/api/plan?' + choicesQuery()).then(function (plan) {
      if (request === planner.request) {
        planner.failed = false;
        $('planBusy').classList.add('hidden');
        setPlan(plan);
      }
    }).catch(function (error) {
      if (request === planner.request) {
        planner.failed = true;
        planner.error = error.message;
        $('planBusy').classList.add('hidden');
        scheduleDraw();
      }
      toast('Planner: ' + error.message, true);
    });
  }

  /** Something the plan depends on changed (tuning, spots): simulate again soon. */
  function planChanged() {
    if (vis.available && vis.sketch) {
      simulateSoon(400);
    }
    if (!planner.available) {
      return;
    }
    clearTimeout(planner.timer);
    planner.timer = setTimeout(requestPlan, 250);
  }

  function setPlan(plan) {
    planner.plan = plan;
    planner.time = Math.min(planner.time, plan.duration);
    renderPlanInfo();
    scheduleDraw();
  }

  function renderPlanInfo() {
    var plan = planner.plan;
    var points = plan.points;
    $('planScore').innerHTML = '<span class="big">' + points.total + '</span><span class="parts">AUTO points if every good volley TIPs<br>'
      + 'TIPs ' + points.tips + ' &middot; LEAVE ' + points.leave + ' &middot; PARK ' + points.park + '</span>';
    var stats = $('planStats');
    stats.innerHTML = '';
    plan.robots.forEach(function (robot) {
      var item = document.createElement('div');
      item.className = 'plan-stat';
      var swatch = document.createElement('span');
      swatch.className = 'swatch';
      swatch.style.background = robot.color;
      var body = document.createElement('div');
      var volleys = plan.volleys.filter(function (volley) { return plan.robots[volley.robot] === robot; });
      body.innerHTML = '<b>' + robot.name + '</b> ' + robot.routine.replace(/_/g, ' ') + ' from ' + robot.start.replace(/_/g, ' ')
        + '<div class="muted">done ' + (robot.finish === null ? '-' : robot.finish.toFixed(1) + ' s')
        + ' &middot; driving ' + robot.driving.toFixed(1) + ' s'
        + ' &middot; LEAVE ' + (robot.leave === null ? 'no' : robot.leave.toFixed(1) + ' s')
        + ' &middot; PARK ' + (robot.parked ? 'yes' : 'NO') + '</div>'
        + '<div class="muted">volleys: ' + (volleys.length ? volleys.map(function (volley) {
          return volley.t0.toFixed(1) + ' s ' + volley.cell + (volley.valid ? '' : ' (DOWN!)');
        }).join(', ') : 'none') + '</div>';
      item.appendChild(swatch);
      item.appendChild(body);
      stats.appendChild(item);
    });
    var warnings = $('planWarnings');
    warnings.innerHTML = '';
    if (!plan.warnings.length) {
      var good = document.createElement('div');
      good.className = 'all-good';
      good.textContent = 'No problems found: no collisions, nobody crosses, every volley hits an upward CELL, both PARK.';
      warnings.appendChild(good);
    }
    plan.warnings.forEach(function (text) {
      var warning = document.createElement('div');
      warning.className = 'warning';
      warning.textContent = text;
      warnings.appendChild(warning);
    });
  }

  function sampleAt(robot, time) {
    var samples = robot.samples;
    if (!samples.length) {
      return [0, 0, 0, 0];
    }
    if (time <= samples[0][0]) {
      return samples[0];
    }
    var low = 0;
    var high = samples.length - 1;
    if (time >= samples[high][0]) {
      return samples[high];
    }
    while (high - low > 1) {
      var middle = (low + high) >> 1;
      if (samples[middle][0] <= time) {
        low = middle;
      } else {
        high = middle;
      }
    }
    var a = samples[low];
    var b = samples[high];
    var f = (time - a[0]) / Math.max(1e-6, b[0] - a[0]);
    var turn = Math.atan2(Math.sin(b[3] - a[3]), Math.cos(b[3] - a[3]));
    return [time, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, a[3] + turn * f];
  }

  function stepAt(robot, time) {
    for (var i = 0; i < robot.steps.length; i++) {
      var step = robot.steps[i];
      if (time >= step.t0 && time < step.t1) {
        return step;
      }
    }
    return null;
  }

  function upCellAt(time) {
    var plan = planner.plan;
    var up = plan.startUpCell;
    plan.tips.forEach(function (tip) {
      if (tip <= time) {
        up = up === 'NEAR' ? 'FAR' : 'NEAR';
      }
    });
    return up;
  }

  function drawPlanner() {
    var context = beginView(planView);
    var plan = planner.plan;
    if (!context) {
      return;
    }
    if (!plan) {
      drawCanvasMessage(context, planView.pixels, planner.failed ? planner.error
        : planner.choices.routine ? 'Simulating the auto\u2026' : 'Choose a routine on the left to plan the auto');
      return;
    }
    var scale = viewScale(planView);
    var time = planner.time;
    var allianceColor = plan.alliance === 'RED' ? '#ef4444' : '#3b82f6';

    // The CELL that is up at this moment.
    var up = upCellAt(time);
    var cell = plan.cells[up];
    var corner = toScreen(planView, cell[0] - 11, cell[1] + 4);
    context.save();
    context.fillStyle = allianceColor;
    context.globalAlpha = 0.3;
    roundRect(context, corner[0], corner[1], 22 * scale, 8 * scale, 2 * scale);
    context.fill();
    context.globalAlpha = 1;
    context.lineWidth = Math.max(2, 0.6 * scale);
    context.strokeStyle = allianceColor;
    context.stroke();
    var middle = toScreen(planView, cell[0], cell[1]);
    context.font = '800 ' + Math.max(10, 2.4 * scale) + 'px system-ui, Segoe UI, sans-serif';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.lineWidth = 3;
    context.strokeStyle = 'rgba(24, 24, 26, 0.8)';
    context.strokeText(up + ' UP', middle[0], middle[1]);
    context.fillStyle = '#f8fafc';
    context.fillText(up + ' UP', middle[0], middle[1]);
    context.restore();

    plan.robots.forEach(function (robot) {
      // Real paths of every drive, the current one bolder.
      var current = stepAt(robot, time);
      robot.steps.forEach(function (step) {
        if (!step.pts) {
          return;
        }
        context.save();
        context.strokeStyle = robot.color;
        context.globalAlpha = step === current ? 1 : 0.55;
        context.lineWidth = Math.max(1.5, (step === current ? 0.75 : 0.45) * scale);
        context.lineJoin = 'round';
        context.lineCap = 'round';
        if (step.label.indexOf('PARK') >= 0) {
          context.setLineDash([Math.max(4, scale * 1.6), Math.max(3, scale * 1.1)]);
        }
        tracePoints(context, planView, step.pts);
        strokeWithEdge(context);
        context.restore();
        // Footprint where the drive ends: the robot really takes this much room.
        var end = sampleAt(robot, step.t1);
        context.save();
        context.globalAlpha = 0.45;
        context.setLineDash([Math.max(3, scale), Math.max(3, scale)]);
        drawRobot(context, planView, end[1], end[2], end[3], 18, null, robot.color, scale);
        context.restore();
      });
      // Where it has been so far.
      context.save();
      context.strokeStyle = '#ffffff';
      context.globalAlpha = 0.85;
      context.lineWidth = Math.max(1.2, 0.28 * scale);
      context.beginPath();
      var started = false;
      robot.samples.forEach(function (sample) {
        if (sample[0] > time) {
          return;
        }
        var point = toScreen(planView, sample[1], sample[2]);
        if (!started) {
          context.moveTo(point[0], point[1]);
          started = true;
        } else {
          context.lineTo(point[0], point[1]);
        }
      });
      strokeWithEdge(context);
      context.restore();
    });

    // Where the robots touch (a red ring, bright while it happens).
    var touching = false;
    (plan.contacts || []).forEach(function (contact) {
      var active = time >= contact[0] - 0.05 && time <= contact[1] + 0.05;
      touching = touching || active;
      var point = toScreen(planView, contact[2], contact[3]);
      var radius = Math.max(9, (active ? 5 : 3.6) * scale);
      context.save();
      context.globalAlpha = active ? 1 : 0.7;
      context.lineWidth = active ? 3 : 2;
      context.strokeStyle = '#ef4444';
      context.fillStyle = active ? 'rgba(239, 68, 68, 0.25)' : 'rgba(239, 68, 68, 0.12)';
      context.beginPath();
      context.arc(point[0], point[1], radius, 0, Math.PI * 2);
      context.fill();
      context.stroke();
      context.fillStyle = '#fca5a5';
      context.font = '800 ' + Math.max(12, 3 * scale) + 'px system-ui, Segoe UI, sans-serif';
      context.textAlign = 'center';
      context.textBaseline = 'middle';
      context.fillText('!', point[0], point[1]);
      context.restore();
    });

    // Robots now, with the aim line while shooting.
    var nowText = [];
    plan.robots.forEach(function (robot, index) {
      var sample = sampleAt(robot, time);
      var step = stepAt(robot, time);
      if (step && step.kind === 'SHOOT') {
        var volley = plan.volleys.filter(function (item) { return item.robot === index && Math.abs(item.t0 - step.t0) < 0.05; })[0];
        if (volley) {
          var target = plan.cells[volley.cell];
          var from = toScreen(planView, sample[1], sample[2]);
          var to = toScreen(planView, target[0], target[1]);
          context.save();
          context.strokeStyle = volley.valid ? '#22c55e' : '#ef4444';
          context.lineWidth = Math.max(1.5, 0.45 * scale);
          context.setLineDash([Math.max(4, scale * 1.4), Math.max(3, scale)]);
          context.beginPath();
          context.moveTo(from[0], from[1]);
          context.lineTo(to[0], to[1]);
          context.stroke();
          context.restore();
        }
      }
      drawRobot(context, planView, sample[1], sample[2], sample[3], 18, robot.color, touching ? '#ef4444' : '#18181A', scale);
      var label = robot.name + ': ' + (step ? step.label : (time < 0.05 ? 'start' : 'done'));
      nowText.push(label);
      var point = toScreen(planView, sample[1], sample[2]);
      context.save();
      context.font = '700 ' + Math.max(10, 2.4 * scale) + 'px system-ui, Segoe UI, sans-serif';
      context.textAlign = 'center';
      context.textBaseline = 'top';
      context.lineWidth = 3;
      context.strokeStyle = 'rgba(24, 24, 26, 0.9)';
      context.strokeText(robot.name, point[0], point[1] + 9.5 * scale);
      context.fillStyle = robot.color;
      context.fillText(robot.name, point[0], point[1] + 9.5 * scale);
      context.restore();
    });
    // Draggable spots last, so a robot standing on one never hides its handle.
    drawSpots(context, plan, scale);
    $('planClock').textContent = time.toFixed(1) + ' s';
    $('planNow').textContent = nowText.join('   |   ') + '   |   ' + up + ' CELL up' + (touching ? '   |   ROBOTS TOUCH' : '');
    $('planNow').classList.toggle('alarm', touching);
  }

  function drawSpots(context, plan, scale) {
    plan.spots.forEach(function (spot) {
      var dragged = planner.dragging && planner.dragging.id === spot.id;
      var x = dragged ? planner.dragging.x : spot.x;
      var y = dragged ? planner.dragging.y : spot.y;
      var point = toScreen(planView, x, y);
      context.save();
      context.beginPath();
      context.arc(point[0], point[1], Math.max(6, 1.9 * scale), 0, Math.PI * 2);
      context.fillStyle = dragged ? '#F2C230' : 'rgba(255, 255, 255, 0.92)';
      context.fill();
      context.lineWidth = 2;
      context.strokeStyle = '#18181A';
      context.stroke();
      context.font = '600 ' + Math.max(10, 2.5 * scale) + 'px system-ui, Segoe UI, sans-serif';
      context.textAlign = 'center';
      context.textBaseline = 'bottom';
      context.lineWidth = 3;
      context.strokeStyle = 'rgba(24, 24, 26, 0.85)';
      context.strokeText(spot.label, point[0], point[1] - Math.max(8, 2.3 * scale));
      context.fillStyle = '#f1f5f9';
      context.fillText(spot.label, point[0], point[1] - Math.max(8, 2.3 * scale));
      context.restore();
    });
  }

  /** A short note in the middle of a square canvas, wrapped to a few lines. */
  function drawCanvasMessage(context, pixels, message) {
    var width = Math.min(420, pixels - 40);
    context.save();
    context.font = '600 15px system-ui, Segoe UI, sans-serif';
    var lines = [];
    var line = '';
    String(message || '').split(' ').forEach(function (word) {
      var next = line ? line + ' ' + word : word;
      if (context.measureText(next).width > width - 32 && line) {
        lines.push(line);
        line = word;
      } else {
        line = next;
      }
    });
    lines.push(line);
    var height = 22 * lines.length + 26;
    var middle = pixels / 2;
    context.fillStyle = 'rgba(24, 24, 26, 0.85)';
    roundRect(context, middle - width / 2, middle - height / 2, width, height, 10);
    context.fill();
    context.fillStyle = '#e2e8f0';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    lines.forEach(function (text, index) {
      context.fillText(text, middle, middle - height / 2 + 24 + index * 22);
    });
    context.restore();
  }

  var timelineGeometry = null;
  function resizeTimeline() {
    drawTimeline();
  }

  function drawTimeline() {
    var plan = planner.plan;
    var prepared = prepareCanvas($('timelineCanvas'));
    if (!prepared || !plan) {
      return;
    }
    var context = prepared.context;
    var width = prepared.width;
    var height = prepared.height;
    var left = 86;
    var right = 14;
    var top = 22;
    var rowHeight = Math.min(40, (height - top - 26) / Math.max(1, plan.robots.length));
    var duration = plan.duration;
    var x = function (time) { return left + time / duration * (width - left - right); };
    timelineGeometry = {left: left, right: right, width: width, duration: duration};

    context.font = '11px ui-monospace, Consolas, monospace';
    context.textBaseline = 'middle';
    context.fillStyle = '#64748b';
    context.textAlign = 'center';
    for (var second = 0; second <= duration; second += 5) {
      context.fillText(second + ' s', x(second), height - 10);
      context.strokeStyle = 'rgba(148, 163, 184, 0.10)';
      context.beginPath();
      context.moveTo(x(second), top - 6);
      context.lineTo(x(second), height - 20);
      context.stroke();
    }
    var safety = duration - plan.parkReserve;
    context.save();
    context.strokeStyle = 'rgba(148, 163, 184, 0.6)';
    context.setLineDash([3, 3]);
    context.beginPath();
    context.moveTo(x(safety), top - 8);
    context.lineTo(x(safety), height - 20);
    context.stroke();
    context.restore();
    context.fillStyle = '#94a3b8';
    context.textAlign = 'left';
    context.fillText('park safety', x(safety) + 4, top - 10);

    plan.robots.forEach(function (robot, index) {
      var rowTop = top + index * rowHeight + 4;
      var barHeight = rowHeight - 10;
      context.fillStyle = robot.color;
      context.textAlign = 'right';
      context.font = '700 12px system-ui, Segoe UI, sans-serif';
      context.fillText(robot.name, left - 10, rowTop + barHeight / 2);
      robot.steps.forEach(function (step) {
        var color = KIND_COLORS[step.kind] || '#475569';
        if (step.label.indexOf('PARK') >= 0) {
          color = '#6366f1';
        }
        if (step.kind === 'SHOOT') {
          var volley = plan.volleys.filter(function (item) { return item.robot === index && Math.abs(item.t0 - step.t0) < 0.05; })[0];
          if (volley && !volley.valid) {
            color = '#ef4444';
          }
        }
        var x0 = x(step.t0);
        var x1 = Math.max(x0 + 2, x(step.t1));
        context.fillStyle = color;
        roundRect(context, x0, rowTop, x1 - x0, barHeight, 4);
        context.fill();
        context.strokeStyle = 'rgba(24, 24, 26, 0.8)';
        context.lineWidth = 1;
        context.stroke();
        var text = step.kind === 'WAIT_UNTIL' ? 'wait' : step.kind === 'SHOOT' ? 'shoot' : step.kind === 'PICKUP' ? 'pickup' : step.label.indexOf('PARK') >= 0 ? 'park' : 'drive';
        if (x1 - x0 > 34) {
          context.fillStyle = step.kind === 'WAIT_UNTIL' ? '#94a3b8' : '#18181A';
          context.textAlign = 'center';
          context.font = '600 11px system-ui, Segoe UI, sans-serif';
          context.fillText(text, (x0 + x1) / 2, rowTop + barHeight / 2);
        }
      });
    });
    (plan.contacts || []).forEach(function (contact) {
      var bandStart = x(contact[0]);
      var bandEnd = Math.max(bandStart + 4, x(contact[1]));
      var bandBottom = top + plan.robots.length * rowHeight;
      context.save();
      context.fillStyle = 'rgba(239, 68, 68, 0.28)';
      context.fillRect(bandStart, top, bandEnd - bandStart, bandBottom - top);
      context.strokeStyle = '#ef4444';
      context.lineWidth = 1;
      context.strokeRect(bandStart + 0.5, top + 0.5, bandEnd - bandStart - 1, bandBottom - top - 1);
      context.fillStyle = '#fca5a5';
      context.font = '700 10px system-ui, Segoe UI, sans-serif';
      if (bandEnd - bandStart > 44) {
        context.textAlign = 'left';
        context.fillText('touch', bandStart + 4, bandBottom - 7);
      } else {
        context.textAlign = bandEnd + 36 < width ? 'left' : 'right';
        context.fillText('touch', bandEnd + 36 < width ? bandEnd + 3 : bandStart - 3, bandBottom - 7);
      }
      context.restore();
    });
    plan.tips.forEach(function (tip, index) {
      context.save();
      context.strokeStyle = '#ef4444';
      context.lineWidth = 1.5;
      context.setLineDash([4, 3]);
      context.beginPath();
      context.moveTo(x(tip), top - 6);
      context.lineTo(x(tip), height - 20);
      context.stroke();
      context.restore();
      context.fillStyle = '#fca5a5';
      context.textAlign = 'center';
      context.font = '700 11px system-ui, Segoe UI, sans-serif';
      context.fillText('TIP ' + (index + 1), x(tip), top - 12);
    });
    context.strokeStyle = '#f8fafc';
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(x(planner.time), top - 6);
    context.lineTo(x(planner.time), height - 20);
    context.stroke();
  }

  function timelineSeek(event) {
    if (!timelineGeometry) {
      return;
    }
    var rect = $('timelineCanvas').getBoundingClientRect();
    var fraction = (event.clientX - rect.left - timelineGeometry.left) / (timelineGeometry.width - timelineGeometry.left - timelineGeometry.right);
    planner.time = Math.max(0, Math.min(timelineGeometry.duration, fraction * timelineGeometry.duration));
    scheduleDraw();
  }

  function setPlaying(playing) {
    planner.playing = playing;
    $('planPlay').textContent = playing ? 'Pause' : 'Play';
    startLoop();
  }

  var loopRunning = false;
  var lastFrame = 0;
  function startLoop() {
    if (!loopRunning) {
      loopRunning = true;
      lastFrame = 0;
      requestAnimationFrame(animate);
    }
  }

  function animate(timestamp) {
    var step = lastFrame ? Math.min(0.1, (timestamp - lastFrame) / 1000) : 0;
    lastFrame = timestamp;
    var active = false;
    if (planner.playing && currentTab === 'planner' && planner.plan && !planner.dragging) {
      active = true;
      planner.time += step * planner.speed;
      if (planner.time > planner.plan.duration) {
        if (planner.loop) {
          planner.time = 0;
        } else {
          planner.time = planner.plan.duration;
          setPlaying(false);
        }
      }
      scheduleDraw();
    }
    if (vis.playing && currentTab === 'paths' && vis.result && !vis.dragging) {
      active = true;
      vis.time += step * vis.speed;
      if (vis.time > vis.result.duration) {
        if (vis.loop) {
          vis.time = 0;
        } else {
          vis.time = vis.result.duration;
          setVisPlaying(false);
        }
      }
      scheduleDraw();
    }
    if (logs.playing && currentTab === 'logs' && logs.current) {
      active = true;
      logs.time += step * logs.speed;
      if (logs.time >= logs.current.duration) {
        logs.time = logs.current.duration;
        setLogPlaying(false);
      }
      scheduleDraw();
    }
    if (planner.playing || vis.playing || logs.playing || active) {
      requestAnimationFrame(animate);
    } else {
      loopRunning = false;
    }
  }

  function nearestSpot(point, reach) {
    var best = null;
    var bestDistance = reach || 4;
    (planner.plan ? planner.plan.spots : []).forEach(function (spot) {
      var distance = Math.hypot(spot.x - point[0], spot.y - point[1]);
      if (distance < bestDistance) {
        best = spot;
        bestDistance = distance;
      }
    });
    return best;
  }

  function wirePlanner() {
    var canvas = $('planCanvas');
    canvas.addEventListener('pointerdown', function (event) {
      var point = pointerField(planView, event);
      var spot = nearestSpot(point, event.pointerType === 'touch' ? 7 : 4);
      if (spot) {
        planner.dragging = {id: spot.id, label: spot.label, x: point[0], y: point[1]};
        canvas.style.cursor = 'grabbing';
        event.preventDefault();
      }
    });
    window.addEventListener('pointermove', function (event) {
      if (planner.dragging) {
        var point = pointerField(planView, event);
        planner.dragging.x = Math.max(0, Math.min(144, point[0]));
        planner.dragging.y = Math.max(0, Math.min(144, point[1]));
        scheduleDraw();
      }
    });
    canvas.addEventListener('pointermove', function (event) {
      var point = pointerField(planView, event);
      $('planCursor').textContent = 'x ' + point[0].toFixed(1) + '   y ' + point[1].toFixed(1);
      if (!planner.dragging) {
        canvas.style.cursor = nearestSpot(point) ? 'grab' : 'crosshair';
      }
    });
    window.addEventListener('pointerup', function () {
      if (!planner.dragging) {
        return;
      }
      var drag = planner.dragging;
      var parameters = Object.assign({spot: drag.id, x: drag.x.toFixed(2), y: drag.y.toFixed(2)}, planner.choices);
      api('/api/plan/spot', parameters).then(function (plan) {
        planner.dragging = null;
        setPlan(plan);
        toast(drag.label + ' moved: the auto uses it now');
        loadState();
      }).catch(function (error) {
        planner.dragging = null;
        toast(error.message, true);
        scheduleDraw();
      });
      canvas.style.cursor = 'crosshair';
    });
    var dragTimeline = false;
    $('timelineCanvas').addEventListener('pointerdown', function (event) {
      dragTimeline = true;
      timelineSeek(event);
      event.preventDefault();
    });
    window.addEventListener('pointermove', function (event) {
      if (dragTimeline) {
        timelineSeek(event);
      }
    });
    window.addEventListener('pointerup', function () { dragTimeline = false; });
    $('planPlay').addEventListener('click', function () { setPlaying(!planner.playing); });
    $('planRestart').addEventListener('click', function () {
      planner.time = 0;
      setPlaying(true);
    });
    $('planSpeed').addEventListener('change', function () { planner.speed = parseFloat($('planSpeed').value); });
    $('planLoop').addEventListener('change', function () { planner.loop = $('planLoop').checked; });
  }


  // ------------------------------------------------------------------ path visualizer

  var HEADING_RULES = [
    ['LINEAR', 'Linear: turn to'],
    ['TANGENT', 'Tangent: face travel'],
    ['REVERSE_TANGENT', 'Reverse: back first'],
    ['CONSTANT', 'Constant'],
    ['FACING_POINT', 'Face a point']
  ];
  var visView = {canvas: $('vCanvas'), wrap: $('vFieldWrap'), pixels: 0, ratio: 1, margin: 14, background: null};
  var vis = {available: false, landmarks: {}, sketch: null, result: null, time: 0, playing: false, speed: 1, loop: true,
    selected: 0, dragging: null, handles: [], request: 0, timer: null, error: ''};

  function exampleSketch() {
    return {name: 'drawnAuto', alliance: 'RED', start: {x: 50, y: 9, h: 90}, segments: [
      {controls: [], end: [50, 19.5], heading: 'LINEAR', deg: 76, markers: [{t: 0.1, name: 'SPIN_UP'}], actions: [{kind: 'SHOOT'}]},
      {controls: [[36, 30]], end: [20, 48], heading: 'LINEAR', deg: 180, markers: [{t: 0.5, name: 'INTAKE_ON'}],
        actions: [{kind: 'PICKUP', seconds: 0.8}]},
      {controls: [[36, 34]], end: [50, 19.5], heading: 'LINEAR', deg: 76, markers: [{t: 0.3, name: 'INTAKE_OFF'}],
        actions: [{kind: 'SHOOT'}]}
    ]};
  }

  function round1(value) {
    return Math.round(value * 10) / 10;
  }

  function snap(value) {
    var step = parseFloat($('vSnap').value) || 0;
    var snapped = step ? Math.round(value / step) * step : round1(value);
    return Math.max(0, Math.min(144, snapped));
  }

  function initVisualizer() {
    return api('/api/visualizer').then(function (info) {
      vis.available = !!info.available;
      $('tabPaths').classList.toggle('hidden', !vis.available);
      if (!vis.available) {
        if (currentTab === 'paths') {
          showTab('live');
        }
        return;
      }
      vis.landmarks = info.landmarks || {};
      vis.actionKinds = info.actions || ['SHOOT', 'PICKUP', 'WAIT', 'WAIT_UNTIL', 'SPIN_UP', 'SPIN_DOWN', 'INTAKE_ON', 'INTAKE_OFF', 'HIVE_TIPPED'];
      $('vAuto').classList.toggle('hidden', !info.autoExport);
      var startPick = $('vStartPick');
      var addTo = $('vAddTo');
      startPick.innerHTML = '<option value="">custom</option>';
      addTo.innerHTML = '<option value="">Line to a spot...</option>';
      Object.keys(vis.landmarks).forEach(function (name) {
        var option = document.createElement('option');
        option.value = name;
        option.textContent = name;
        if (name.indexOf('Start') === 0) {
          startPick.appendChild(option);
        } else {
          addTo.appendChild(option);
        }
      });
      try {
        vis.sketch = JSON.parse(localStorage.getItem('baygo.sketch') || 'null');
      } catch (error) {
        vis.sketch = null;
      }
      if (!validSketch(vis.sketch)) {
        vis.sketch = exampleSketch();
      }
      $('vAlliance').value = vis.sketch.alliance === 'BLUE' ? 'BLUE' : 'RED';
      renderSketchEditor();
      if (currentTab === 'paths') {
        simulateSoon(0);
      }
    }).catch(function () {
      $('tabPaths').classList.add('hidden');
    });
  }

  function validSketch(sketch) {
    return !!(sketch && sketch.start && isFinite(sketch.start.x) && isFinite(sketch.start.y)
      && Array.isArray(sketch.segments) && sketch.segments.length
      && sketch.segments.every(function (segment) {
        return Array.isArray(segment.end) && segment.end.length === 2 && Array.isArray(segment.controls || []);
      }));
  }

  function sketchChanged(delay) {
    localStorage.setItem('baygo.sketch', JSON.stringify(vis.sketch));
    simulateSoon(delay === undefined ? 300 : delay);
    scheduleDraw();
  }

  function simulateSoon(delay) {
    if (!vis.available) {
      return;
    }
    clearTimeout(vis.timer);
    vis.timer = setTimeout(simulate, delay || 0);
  }

  function simulate() {
    var request = ++vis.request;
    $('vBusy').classList.remove('hidden');
    api('/api/visualizer/simulate', {sketch: JSON.stringify(vis.sketch)}).then(function (result) {
      if (request !== vis.request) {
        return;
      }
      $('vBusy').classList.add('hidden');
      vis.result = result;
      vis.error = '';
      vis.time = Math.min(vis.time, result.duration);
      renderVisResult();
      scheduleDraw();
    }).catch(function (error) {
      if (request !== vis.request) {
        return;
      }
      $('vBusy').classList.add('hidden');
      vis.result = null;
      vis.error = error.message;
      renderVisResult();
      scheduleDraw();
    });
  }

  function renderVisResult() {
    var box = $('vResult');
    var warnings = $('vWarnings');
    warnings.innerHTML = '';
    if (!vis.result) {
      box.innerHTML = '<span class="parts">' + (vis.error ? 'Could not drive it: ' + vis.error : 'Draw a path to see it driven.') + '</span>';
      return;
    }
    var result = vis.result;
    box.innerHTML = '<span class="big">' + result.duration.toFixed(1) + ' s</span><span class="parts">'
      + (result.finished ? 'driven by the BAYGO follower with your tuning' : 'NOT finished') + '<br>'
      + Math.round(result.length) + ' in &middot; max error ' + result.maxError.toFixed(1) + ' in &middot; ends '
      + result.endError.toFixed(1) + ' in off'
      + (result.actions && result.actions.length ? '<br>' + result.actions.length + ' actions, ' + (result.markers || []).length
        + ' markers: "Copy auto OpMode" makes it a full auto' : '') + '</span>';
    if (!result.warnings.length) {
      var good = document.createElement('div');
      good.className = 'all-good';
      good.textContent = 'No problems: clear of the HIVE frame and the walls, stays on your side.';
      warnings.appendChild(good);
    }
    result.warnings.forEach(function (text) {
      var warning = document.createElement('div');
      warning.className = 'warning';
      warning.textContent = text;
      warnings.appendChild(warning);
    });
    var cards = document.querySelectorAll('.v-seg .v-time');
    (result.segments || []).forEach(function (segment, index) {
      if (cards[index]) {
        cards[index].textContent = segment.t0.toFixed(1) + '-' + segment.t1.toFixed(1) + ' s';
      }
    });
  }

  function segmentStart(index) {
    return index === 0 ? [vis.sketch.start.x, vis.sketch.start.y] : vis.sketch.segments[index - 1].end;
  }

  function segmentControlPoints(index) {
    var segment = vis.sketch.segments[index];
    return [segmentStart(index)].concat(segment.controls || [], [segment.end]);
  }

  function bezier(points, t) {
    var work = points.map(function (point) { return [point[0], point[1]]; });
    for (var level = work.length - 1; level > 0; level--) {
      for (var i = 0; i < level; i++) {
        work[i][0] += (work[i + 1][0] - work[i][0]) * t;
        work[i][1] += (work[i + 1][1] - work[i][1]) * t;
      }
    }
    return work[0];
  }

  /** Heading (radians) the robot has at the end of a segment, as the library will build it. */
  function endHeading(index) {
    var segment = vis.sketch.segments[index];
    var points = segmentControlPoints(index);
    var last = points[points.length - 1];
    var before = points[points.length - 2];
    switch (segment.heading) {
      case 'TANGENT':
        return Math.atan2(last[1] - before[1], last[0] - before[0]);
      case 'REVERSE_TANGENT':
        return Math.atan2(last[1] - before[1], last[0] - before[0]) + Math.PI;
      case 'FACING_POINT':
        var face = segment.face || [72, 72];
        return Math.atan2(face[1] - last[1], face[0] - last[0]);
      default:
        return (segment.deg || 0) * Math.PI / 180;
    }
  }

  function headingBefore(index) {
    return index === 0 ? vis.sketch.start.h * Math.PI / 180 : endHeading(index - 1);
  }

  function degrees(radians) {
    var value = radians * 180 / Math.PI;
    value = ((value + 180) % 360 + 360) % 360 - 180;
    return Math.round(value * 10) / 10;
  }

  function addSegment(end, curve) {
    var segments = vis.sketch.segments;
    var index = segments.length;
    var from = segmentStart(index);
    var heading = degrees(headingBefore(index));
    var segment = {controls: [], end: [snap(end[0]), snap(end[1])], heading: 'LINEAR', deg: heading};
    if (curve) {
      var middle = [(from[0] + segment.end[0]) / 2, (from[1] + segment.end[1]) / 2];
      var dx = segment.end[0] - from[0];
      var dy = segment.end[1] - from[1];
      segment.controls.push([snap(middle[0] - dy * 0.3), snap(middle[1] + dx * 0.3)]);
    }
    segments.push(segment);
    vis.selected = segments.length - 1;
    renderSketchEditor();
    sketchChanged(0);
  }

  function nextFreePoint() {
    var last = vis.sketch.segments.length ? vis.sketch.segments[vis.sketch.segments.length - 1].end : [vis.sketch.start.x, vis.sketch.start.y];
    var x = last[0] + 24 <= 136 ? last[0] + 24 : last[0] - 24;
    return [x, last[1]];
  }

  function numberInput(value, step, onChange) {
    var input = document.createElement('input');
    input.type = 'number';
    input.step = step;
    input.value = round1(value);
    input.addEventListener('change', function () {
      var number = parseFloat(input.value);
      if (isFinite(number)) {
        onChange(number);
      }
    });
    return input;
  }

  function labeled(text, element, wide) {
    var label = document.createElement('label');
    if (wide) {
      label.className = 'wide';
    }
    label.appendChild(document.createTextNode(text));
    label.appendChild(element);
    return label;
  }

  function smallButton(text, title, onClick) {
    var button = document.createElement('button');
    button.className = 'ghost';
    button.textContent = text;
    button.title = title;
    button.addEventListener('click', function (event) {
      event.stopPropagation();
      onClick();
    });
    return button;
  }

  function renderSketchEditor() {
    var sketch = vis.sketch;
    $('vName').value = sketch.name || 'drawnPath';
    $('vStartX').value = round1(sketch.start.x);
    $('vStartY').value = round1(sketch.start.y);
    $('vStartH').value = round1(sketch.start.h || 0);
    var root = $('vSegments');
    root.innerHTML = '';
    sketch.segments.forEach(function (segment, index) {
      var card = document.createElement('div');
      card.className = 'v-seg' + (index === vis.selected ? ' selected' : '');
      card.addEventListener('click', function () {
        if (vis.selected !== index) {
          vis.selected = index;
          document.querySelectorAll('.v-seg').forEach(function (item, itemIndex) {
            item.classList.toggle('selected', itemIndex === index);
          });
          scheduleDraw();
        }
      });

      var head = document.createElement('div');
      head.className = 'v-seg-head';
      var number = document.createElement('span');
      number.className = 'v-num';
      number.textContent = index + 1;
      var title = document.createElement('b');
      var controls = (segment.controls || []).length;
      title.textContent = controls ? 'Curve (' + controls + ' control' + (controls > 1 ? 's' : '') + ')' : 'Line';
      var time = document.createElement('span');
      time.className = 'v-time';
      var tools = document.createElement('span');
      tools.className = 'tools';
      tools.appendChild(smallButton('\u2191', 'Move up', function () {
        if (index > 0) {
          var moved = sketch.segments.splice(index, 1)[0];
          sketch.segments.splice(index - 1, 0, moved);
          vis.selected = index - 1;
          renderSketchEditor();
          sketchChanged(0);
        }
      }));
      tools.appendChild(smallButton('\u2193', 'Move down', function () {
        if (index < sketch.segments.length - 1) {
          var moved = sketch.segments.splice(index, 1)[0];
          sketch.segments.splice(index + 1, 0, moved);
          vis.selected = index + 1;
          renderSketchEditor();
          sketchChanged(0);
        }
      }));
      tools.appendChild(smallButton('\u2715', 'Delete', function () { deleteSegment(index); }));
      head.appendChild(number);
      head.appendChild(title);
      head.appendChild(time);
      head.appendChild(tools);
      card.appendChild(head);

      var grid = document.createElement('div');
      grid.className = 'v-grid';
      grid.appendChild(labeled('end x', numberInput(segment.end[0], 0.5, function (value) {
        segment.end[0] = Math.max(0, Math.min(144, value));
        sketchChanged();
      })));
      grid.appendChild(labeled('end y', numberInput(segment.end[1], 0.5, function (value) {
        segment.end[1] = Math.max(0, Math.min(144, value));
        sketchChanged();
      })));
      var rule = document.createElement('select');
      HEADING_RULES.forEach(function (item) {
        var option = document.createElement('option');
        option.value = item[0];
        option.textContent = item[1];
        rule.appendChild(option);
      });
      rule.value = segment.heading || 'LINEAR';
      rule.addEventListener('change', function () {
        if (rule.value === 'LINEAR' || rule.value === 'CONSTANT') {
          segment.deg = degrees(endHeading(index));
        }
        segment.heading = rule.value;
        if (rule.value === 'FACING_POINT' && !segment.face) {
          segment.face = [59.25, 72];
        }
        renderSketchEditor();
        sketchChanged(0);
      });
      grid.appendChild(labeled('heading', rule, true));
      if (segment.heading === 'LINEAR' || segment.heading === 'CONSTANT' || !segment.heading) {
        grid.appendChild(labeled(segment.heading === 'CONSTANT' ? 'hold (deg)' : 'end (deg)', numberInput(segment.deg || 0, 5, function (value) {
          segment.deg = value;
          sketchChanged();
        })));
      }
      if (segment.heading === 'FACING_POINT') {
        segment.face = segment.face || [59.25, 72];
        grid.appendChild(labeled('face x', numberInput(segment.face[0], 0.5, function (value) {
          segment.face[0] = value;
          sketchChanged();
        })));
        grid.appendChild(labeled('face y', numberInput(segment.face[1], 0.5, function (value) {
          segment.face[1] = value;
          sketchChanged();
        })));
      }
      card.appendChild(grid);

      var controlRow = document.createElement('div');
      controlRow.className = 'v-controls';
      controlRow.appendChild(document.createTextNode('control points'));
      controlRow.appendChild(smallButton('+', 'Add a control point (bend the segment)', function () {
        var points = segmentControlPoints(index);
        var a = points[points.length - 2];
        var b = points[points.length - 1];
        segment.controls = segment.controls || [];
        if (segment.controls.length >= 8) {
          toast('8 control points at most', true);
          return;
        }
        var dx = b[0] - a[0];
        var dy = b[1] - a[1];
        segment.controls.push([snap((a[0] + b[0]) / 2 - dy * 0.25), snap((a[1] + b[1]) / 2 + dx * 0.25)]);
        vis.selected = index;
        renderSketchEditor();
        sketchChanged(0);
      }));
      controlRow.appendChild(smallButton('\u2212', 'Remove the last control point', function () {
        if ((segment.controls || []).length) {
          segment.controls.pop();
          renderSketchEditor();
          sketchChanged(0);
        }
      }));
      card.appendChild(controlRow);
      card.appendChild(stepEditor(segment));
      root.appendChild(card);
    });
    renderVisResult();
  }

  function deleteSegment(index) {
    if (vis.sketch.segments.length <= 1) {
      toast('A path needs at least one segment', true);
      return;
    }
    vis.sketch.segments.splice(index, 1);
    vis.selected = Math.min(vis.selected, vis.sketch.segments.length - 1);
    renderSketchEditor();
    sketchChanged(0);
  }

  function drawVisualizer() {
    var context = beginView(visView);
    if (!context || !vis.sketch) {
      return;
    }
    var scale = viewScale(visView);
    var sketch = vis.sketch;
    var result = vis.result;
    var handles = [];

    // A match log from the Logs tab, to compare the drawing with a real run.
    if ($('vOverlay').checked && logs.current && logs.current.trail.length) {
      drawTrail(context, visView, logs.current.trail, Infinity, 'rgba(34, 211, 238, 0.9)', Math.max(1.4, 0.4 * scale));
    }

    // Where the robot really drove, with its footprint every half second.
    if (result && result.samples.length) {
      if ($('vGhosts').checked) {
        var nextGhost = 0;
        result.samples.forEach(function (sample) {
          if (sample[0] + 1e-6 >= nextGhost) {
            context.save();
            context.globalAlpha = 0.22;
            drawRobot(context, visView, sample[1], sample[2], sample[3], 18, null, '#f8fafc', scale);
            context.restore();
            nextGhost += 0.5;
          }
        });
      }
      context.save();
      context.strokeStyle = '#ffffff';
      context.lineWidth = Math.max(1.4, 0.3 * scale);
      context.lineJoin = 'round';
      context.beginPath();
      result.samples.forEach(function (sample, index) {
        var point = toScreen(visView, sample[1], sample[2]);
        if (index === 0) {
          context.moveTo(point[0], point[1]);
        } else {
          context.lineTo(point[0], point[1]);
        }
      });
      strokeWithEdge(context);
      context.restore();
    }

    // The drawn segments: curve, control polygon and handles.
    sketch.segments.forEach(function (segment, index) {
      var points = segmentControlPoints(index);
      var selected = index === vis.selected;
      context.save();
      context.strokeStyle = selected ? '#FFE58A' : '#F2C230';
      context.globalAlpha = selected ? 1 : 0.8;
      context.lineWidth = Math.max(2, (selected ? 0.7 : 0.5) * scale);
      context.setLineDash([Math.max(5, scale * 1.4), Math.max(4, scale)]);
      context.beginPath();
      for (var step = 0; step <= 48; step++) {
        var point = bezier(points, step / 48);
        var screen = toScreen(visView, point[0], point[1]);
        if (step === 0) {
          context.moveTo(screen[0], screen[1]);
        } else {
          context.lineTo(screen[0], screen[1]);
        }
      }
      strokeWithEdge(context);
      context.restore();
      if ((segment.controls || []).length) {
        context.save();
        context.strokeStyle = 'rgba(248, 250, 252, 0.6)';
        context.lineWidth = 1;
        context.setLineDash([3, 4]);
        context.beginPath();
        points.forEach(function (point, pointIndex) {
          var screen = toScreen(visView, point[0], point[1]);
          if (pointIndex === 0) {
            context.moveTo(screen[0], screen[1]);
          } else {
            context.lineTo(screen[0], screen[1]);
          }
        });
        context.stroke();
        context.restore();
      }
      // Footprint and heading at the end of the segment.
      context.save();
      context.globalAlpha = selected ? 0.9 : 0.55;
      context.setLineDash([Math.max(3, scale), Math.max(3, scale)]);
      drawRobot(context, visView, segment.end[0], segment.end[1], endHeading(index), 18, null, selected ? '#FFE58A' : '#F2C230', scale);
      context.restore();
      if (segment.heading === 'FACING_POINT') {
        var face = segment.face || [72, 72];
        var faceScreen = toScreen(visView, face[0], face[1]);
        var endScreen = toScreen(visView, segment.end[0], segment.end[1]);
        context.save();
        context.strokeStyle = '#e879f9';
        context.setLineDash([3, 4]);
        context.beginPath();
        context.moveTo(endScreen[0], endScreen[1]);
        context.lineTo(faceScreen[0], faceScreen[1]);
        context.stroke();
        context.setLineDash([]);
        context.lineWidth = 2;
        context.beginPath();
        context.arc(faceScreen[0], faceScreen[1], 7, 0, Math.PI * 2);
        context.moveTo(faceScreen[0] - 11, faceScreen[1]);
        context.lineTo(faceScreen[0] + 11, faceScreen[1]);
        context.moveTo(faceScreen[0], faceScreen[1] - 11);
        context.lineTo(faceScreen[0], faceScreen[1] + 11);
        context.stroke();
        context.restore();
        handles.push({kind: 'face', segment: index, x: face[0], y: face[1]});
      }
      (segment.controls || []).forEach(function (control, controlIndex) {
        handles.push({kind: 'control', segment: index, control: controlIndex, x: control[0], y: control[1]});
      });
      handles.push({kind: 'end', segment: index, x: segment.end[0], y: segment.end[1]});
    });

    drawSteps(context, scale);

    // Start pose.
    context.save();
    drawRobot(context, visView, sketch.start.x, sketch.start.y, sketch.start.h * Math.PI / 180, 18, null, '#22c55e', scale);
    context.restore();
    handles.push({kind: 'start', x: sketch.start.x, y: sketch.start.y});

    // Problems found by the field check.
    (result ? result.marks : []).forEach(function (mark) {
      var point = toScreen(visView, mark[1], mark[2]);
      context.save();
      context.strokeStyle = '#ef4444';
      context.fillStyle = 'rgba(239, 68, 68, 0.22)';
      context.lineWidth = 3;
      context.beginPath();
      context.arc(point[0], point[1], Math.max(10, 4 * scale), 0, Math.PI * 2);
      context.fill();
      context.stroke();
      context.fillStyle = '#fecaca';
      context.font = '800 ' + Math.max(12, 3 * scale) + 'px system-ui, Segoe UI, sans-serif';
      context.textAlign = 'center';
      context.textBaseline = 'middle';
      context.fillText('!', point[0], point[1]);
      context.restore();
    });

    // Handles on top.
    handles.forEach(function (handle) {
      var dragged = vis.dragging && vis.dragging.handle === handle.kind + handle.segment + ':' + handle.control;
      var point = toScreen(visView, handle.x, handle.y);
      context.save();
      context.lineWidth = 2;
      context.strokeStyle = '#18181A';
      context.beginPath();
      if (handle.kind === 'control') {
        context.arc(point[0], point[1], Math.max(5, 1.5 * scale), 0, Math.PI * 2);
        context.fillStyle = dragged ? '#FFE58A' : 'rgba(24, 24, 26, 0.88)';
        context.fill();
        context.strokeStyle = '#f8fafc';
        context.stroke();
      } else if (handle.kind === 'face') {
        context.arc(point[0], point[1], Math.max(4, 1.1 * scale), 0, Math.PI * 2);
        context.fillStyle = '#e879f9';
        context.fill();
        context.stroke();
      } else {
        context.arc(point[0], point[1], Math.max(7, 2 * scale), 0, Math.PI * 2);
        context.fillStyle = handle.kind === 'start' ? '#22c55e' : (dragged ? '#FFE58A' : '#f8fafc');
        context.fill();
        context.stroke();
        context.fillStyle = '#18181A';
        context.font = '800 ' + Math.max(9, 2.2 * scale) + 'px system-ui, Segoe UI, sans-serif';
        context.textAlign = 'center';
        context.textBaseline = 'middle';
        context.fillText(handle.kind === 'start' ? 'S' : String(handle.segment + 1), point[0], point[1] + 0.5);
      }
      context.restore();
    });
    vis.handles = handles;

    // The robot at the chosen moment.
    var nowText = 'draw a path';
    if (result && result.samples.length) {
      var sample = sampleAt({samples: result.samples}, vis.time);
      drawRobot(context, visView, sample[1], sample[2], sample[3], 18, '#F2C230', '#18181A', scale);
      var current = 0;
      result.segments.forEach(function (segment, index) {
        if (vis.time >= segment.t0) {
          current = index;
        }
      });
      nowText = vis.time >= result.duration - 0.01 ? 'done' : 'segment ' + (current + 1) + ' of ' + result.segments.length;
      nowText += '   |   x ' + sample[1].toFixed(1) + '  y ' + sample[2].toFixed(1) + '  heading ' + Math.round(degrees(sample[3])) + '\u00b0';
    } else if (vis.error) {
      drawCanvasMessage(context, visView.pixels, vis.error);
    }
    $('vClock').textContent = vis.time.toFixed(1) + ' s';
    $('vNow').textContent = nowText;
  }

  var visTimelineGeometry = null;
  function drawVisTimeline() {
    var prepared = prepareCanvas($('vTimeline'));
    var result = vis.result;
    if (!prepared || !result) {
      return;
    }
    var context = prepared.context;
    var width = prepared.width;
    var height = prepared.height;
    var left = 16;
    var right = 16;
    var top = 24;
    var duration = Math.max(1, Math.ceil(result.duration));
    var x = function (time) { return left + time / duration * (width - left - right); };
    visTimelineGeometry = {left: left, right: right, width: width, duration: duration};
    context.font = '11px ui-monospace, Consolas, monospace';
    context.textBaseline = 'middle';
    context.textAlign = 'center';
    var tick = duration > 20 ? 5 : duration > 8 ? 2 : 1;
    for (var second = 0; second <= duration; second += tick) {
      context.fillStyle = '#64748b';
      context.fillText(second + ' s', x(second), height - 10);
      context.strokeStyle = 'rgba(148, 163, 184, 0.10)';
      context.beginPath();
      context.moveTo(x(second), top - 6);
      context.lineTo(x(second), height - 20);
      context.stroke();
    }
    var barTop = top + 4;
    var barHeight = Math.min(34, height - top - 40);
    result.segments.forEach(function (segment, index) {
      var x0 = x(segment.t0);
      var x1 = Math.max(x0 + 2, x(segment.t1));
      context.fillStyle = index === vis.selected ? '#F2C230' : '#8C6E12';
      roundRect(context, x0, barTop, x1 - x0, barHeight, 4);
      context.fill();
      context.strokeStyle = 'rgba(24, 24, 26, 0.8)';
      context.stroke();
      if (x1 - x0 > 22) {
        context.fillStyle = '#18181A';
        context.font = '700 11px system-ui, Segoe UI, sans-serif';
        context.fillText(String(index + 1), (x0 + x1) / 2, barTop + barHeight / 2);
      }
    });
    (result.actions || []).forEach(function (action) {
      var x0 = x(action.t0);
      var x1 = Math.max(x0 + 3, x(action.t1));
      context.fillStyle = ACTION_COLORS[action.kind] || '#a78bfa';
      roundRect(context, x0, barTop, x1 - x0, barHeight, 4);
      context.fill();
      if (x1 - x0 > 40) {
        context.fillStyle = '#18181A';
        context.font = '700 10px system-ui, Segoe UI, sans-serif';
        context.fillText(action.kind.replace(/_/g, ' '), (x0 + x1) / 2, barTop + barHeight / 2);
      }
    });
    (result.markers || []).forEach(function (marker) {
      var markerX = x(marker.t);
      context.fillStyle = '#38bdf8';
      context.beginPath();
      context.moveTo(markerX, barTop - 1);
      context.lineTo(markerX - 4, barTop - 8);
      context.lineTo(markerX + 4, barTop - 8);
      context.closePath();
      context.fill();
    });
    (result.marks || []).forEach(function (mark) {
      context.save();
      context.strokeStyle = '#ef4444';
      context.lineWidth = 2;
      context.beginPath();
      context.moveTo(x(mark[0]), top - 8);
      context.lineTo(x(mark[0]), barTop + barHeight + 6);
      context.stroke();
      context.restore();
      context.fillStyle = '#fca5a5';
      context.font = '800 11px system-ui, Segoe UI, sans-serif';
      context.fillText('!', x(mark[0]), top - 13);
    });
    context.strokeStyle = '#f8fafc';
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(x(vis.time), top - 6);
    context.lineTo(x(vis.time), height - 20);
    context.stroke();
  }

  function visSeek(event) {
    if (!visTimelineGeometry || !vis.result) {
      return;
    }
    var rect = $('vTimeline').getBoundingClientRect();
    var geometry = visTimelineGeometry;
    var fraction = (event.clientX - rect.left - geometry.left) / (geometry.width - geometry.left - geometry.right);
    vis.time = Math.max(0, Math.min(vis.result.duration, fraction * geometry.duration));
    scheduleDraw();
  }

  function setVisPlaying(playing) {
    vis.playing = playing;
    $('vPlay').textContent = playing ? 'Pause' : 'Play';
    if (playing && vis.result && vis.time >= vis.result.duration - 0.01) {
      vis.time = 0;
    }
    startLoop();
  }

  function nearestHandle(point, reach) {
    var best = null;
    var bestDistance = reach;
    for (var i = vis.handles.length - 1; i >= 0; i--) {
      var handle = vis.handles[i];
      var distance = Math.hypot(handle.x - point[0], handle.y - point[1]);
      if (distance < bestDistance) {
        best = handle;
        bestDistance = distance;
      }
    }
    return best;
  }

  function moveHandle(handle, x, y) {
    var sketch = vis.sketch;
    if (handle.kind === 'start') {
      sketch.start.x = x;
      sketch.start.y = y;
      $('vStartPick').value = '';
    } else if (handle.kind === 'end') {
      sketch.segments[handle.segment].end = [x, y];
    } else if (handle.kind === 'control') {
      sketch.segments[handle.segment].controls[handle.control] = [x, y];
    } else if (handle.kind === 'face') {
      sketch.segments[handle.segment].face = [x, y];
    }
  }

  function wireVisualizer() {
    var canvas = $('vCanvas');
    canvas.addEventListener('pointerdown', function (event) {
      var point = pointerField(visView, event);
      var handle = nearestHandle(point, event.pointerType === 'touch' ? 7 : 4);
      if (!handle) {
        return;
      }
      vis.dragging = {kind: handle.kind, segment: handle.segment, control: handle.control,
        handle: handle.kind + handle.segment + ':' + handle.control, moved: false};
      if (handle.segment !== undefined && vis.selected !== handle.segment) {
        vis.selected = handle.segment;
        document.querySelectorAll('.v-seg').forEach(function (item, itemIndex) {
          item.classList.toggle('selected', itemIndex === handle.segment);
        });
      }
      canvas.style.cursor = 'grabbing';
      event.preventDefault();
      scheduleDraw();
    });
    window.addEventListener('pointermove', function (event) {
      if (!vis.dragging) {
        return;
      }
      var point = pointerField(visView, event);
      moveHandle(vis.dragging, snap(point[0]), snap(point[1]));
      vis.dragging.moved = true;
      scheduleDraw();
    });
    window.addEventListener('pointerup', function () {
      if (!vis.dragging) {
        return;
      }
      var moved = vis.dragging.moved;
      vis.dragging = null;
      $('vCanvas').style.cursor = 'crosshair';
      if (moved) {
        renderSketchEditor();
        sketchChanged(0);
      } else {
        scheduleDraw();
      }
    });
    canvas.addEventListener('pointermove', function (event) {
      var point = pointerField(visView, event);
      $('vCursor').textContent = 'x ' + point[0].toFixed(1) + '   y ' + point[1].toFixed(1);
      if (!vis.dragging) {
        canvas.style.cursor = nearestHandle(point, 4) ? 'grab' : 'crosshair';
      }
    });
    canvas.addEventListener('dblclick', function (event) {
      var point = pointerField(visView, event);
      if (point[0] < 0 || point[0] > 144 || point[1] < 0 || point[1] > 144 || nearestHandle(point, 4)) {
        return;
      }
      if (vis.sketch.segments.length >= 40) {
        toast('40 segments at most', true);
        return;
      }
      addSegment(point, false);
    });
    canvas.addEventListener('wheel', function (event) {
      var point = pointerField(visView, event);
      var handle = nearestHandle(point, 5);
      if (!handle || (handle.kind !== 'end' && handle.kind !== 'start')) {
        return;
      }
      event.preventDefault();
      var change = event.deltaY < 0 ? 5 : -5;
      if (handle.kind === 'start') {
        vis.sketch.start.h = degrees((vis.sketch.start.h + change) * Math.PI / 180);
      } else {
        var segment = vis.sketch.segments[handle.segment];
        if (segment.heading !== 'LINEAR' && segment.heading !== 'CONSTANT') {
          segment.deg = degrees(endHeading(handle.segment));
          segment.heading = 'LINEAR';
        }
        segment.deg = degrees(((segment.deg || 0) + change) * Math.PI / 180);
      }
      renderSketchEditor();
      sketchChanged(250);
    }, {passive: false});

    var dragTimeline = false;
    $('vTimeline').addEventListener('pointerdown', function (event) {
      dragTimeline = true;
      visSeek(event);
      event.preventDefault();
    });
    window.addEventListener('pointermove', function (event) {
      if (dragTimeline) {
        visSeek(event);
      }
    });
    window.addEventListener('pointerup', function () { dragTimeline = false; });

    $('vName').addEventListener('change', function () {
      vis.sketch.name = $('vName').value;
      sketchChanged(0);
    });
    [['vStartX', 'x'], ['vStartY', 'y'], ['vStartH', 'h']].forEach(function (pair) {
      $(pair[0]).addEventListener('change', function () {
        var value = parseFloat($(pair[0]).value);
        if (isFinite(value)) {
          vis.sketch.start[pair[1]] = pair[1] === 'h' ? value : Math.max(0, Math.min(144, value));
          $('vStartPick').value = '';
          sketchChanged();
        }
      });
    });
    $('vStartPick').addEventListener('change', function () {
      var pose = vis.landmarks[$('vStartPick').value];
      if (pose) {
        vis.sketch.start = {x: pose[0], y: pose[1], h: pose[2]};
        renderSketchEditor();
        sketchChanged(0);
      }
    });
    $('vAddTo').addEventListener('change', function () {
      var pose = vis.landmarks[$('vAddTo').value];
      $('vAddTo').value = '';
      if (pose) {
        vis.sketch.segments.push({controls: [], end: [pose[0], pose[1]], heading: 'LINEAR', deg: pose[2]});
        vis.selected = vis.sketch.segments.length - 1;
        renderSketchEditor();
        sketchChanged(0);
      }
    });
    $('vAddLine').addEventListener('click', function () { addSegment(nextFreePoint(), false); });
    $('vAddCurve').addEventListener('click', function () { addSegment(nextFreePoint(), true); });
    $('vAlliance').addEventListener('change', function () {
      vis.sketch.alliance = $('vAlliance').value;
      sketchChanged(0);
    });
    $('vSnap').addEventListener('change', function () { localStorage.setItem('baygo.snap', $('vSnap').value); });
    $('vSnap').value = localStorage.getItem('baygo.snap') || '1';
    $('vGhosts').addEventListener('change', scheduleDraw);
    $('vOverlay').addEventListener('change', function () {
      if ($('vOverlay').checked && !logs.current) {
        toast('Open a match log in the Logs tab first', true);
      }
      scheduleDraw();
    });
    $('vAuto').addEventListener('click', copyAuto);
    $('vRoute').addEventListener('click', routeSelected);
    $('vCopy').addEventListener('click', function () {
      if (!vis.result) {
        toast('Nothing to copy yet', true);
        return;
      }
      showModal('Paste into your OpMode or a paths class', vis.result.java);
      copyText(vis.result.java).then(function (ok) {
        if (ok) {
          toast('Java copied');
        }
      });
    });
    $('vSave').addEventListener('click', function () {
      var file = new Blob([JSON.stringify(vis.sketch, null, 2)], {type: 'application/json'});
      var link = document.createElement('a');
      link.href = URL.createObjectURL(file);
      link.download = (vis.sketch.name || 'drawnPath') + '.baygo.json';
      document.body.appendChild(link);
      link.click();
      document.body.removeChild(link);
      setTimeout(function () { URL.revokeObjectURL(link.href); }, 2000);
    });
    $('vOpen').addEventListener('click', function () { $('vFile').click(); });
    $('vFile').addEventListener('change', function () {
      var file = $('vFile').files[0];
      if (!file) {
        return;
      }
      var reader = new FileReader();
      reader.onload = function () {
        try {
          var sketch = JSON.parse(reader.result);
          if (!validSketch(sketch)) {
            throw new Error('not a BAYGO path file');
          }
          vis.sketch = sketch;
          vis.selected = 0;
          vis.time = 0;
          $('vAlliance').value = sketch.alliance === 'BLUE' ? 'BLUE' : 'RED';
          renderSketchEditor();
          sketchChanged(0);
          toast('Opened ' + file.name);
        } catch (error) {
          toast('Could not open it: ' + error.message, true);
        }
        $('vFile').value = '';
      };
      reader.readAsText(file);
    });
    $('vNew').addEventListener('click', function () {
      if (!confirm('Start a new path? The current one is replaced (save it first if you need it).')) {
        return;
      }
      var start = vis.sketch.start;
      vis.sketch = {name: 'drawnAuto', alliance: vis.sketch.alliance, start: {x: start.x, y: start.y, h: start.h},
        segments: [{controls: [], end: [Math.min(136, start.x + 24), start.y], heading: 'LINEAR', deg: start.h}]};
      vis.selected = 0;
      vis.time = 0;
      renderSketchEditor();
      sketchChanged(0);
    });
    $('vPlay').addEventListener('click', function () { setVisPlaying(!vis.playing); });
    $('vRestart').addEventListener('click', function () {
      vis.time = 0;
      setVisPlaying(true);
    });
    $('vSpeed').addEventListener('change', function () { vis.speed = parseFloat($('vSpeed').value); });
    $('vLoop').addEventListener('change', function () { vis.loop = $('vLoop').checked; });
  }


  // ------------------------------------------------------------------ suggestions and self-test checklist

  var notices = {signature: ''};
  var CHECK_ICONS = {PASS: '\u2713', WARN: '!', FAIL: '\u2715', RUN: '\u2026', WAIT: '\u25cb', SKIP: '\u2013'};

  function preciseNumber(value) {
    if (typeof value !== 'number' || !isFinite(value)) {
      return String(value);
    }
    return String(Number(value.toPrecision(6)));
  }

  function renderNotices(packet) {
    var suggestions = packet.suggestions || [];
    var checklist = packet.checklist || {title: '', items: []};
    var actions = packet.actions || [];
    var signature = JSON.stringify([suggestions, checklist, actions, tuning.version]);
    if (signature === notices.signature) {
      return;
    }
    notices.signature = signature;
    var root = $('notices');
    root.innerHTML = '';
    if (actions.length) {
      root.appendChild(actionsCard(actions));
    }
    if (suggestions.length) {
      root.appendChild(suggestionCard(suggestions));
    }
    if (checklist.items && checklist.items.length) {
      root.appendChild(checklistCard(checklist));
    }
  }

  /** Buttons the running OpMode offers (for example "BAYGO 14 - Zero & Limits": mark an end, zero here). */
  function actionsCard(actions) {
    var card = document.createElement('div');
    card.className = 'notice actions-card';
    noticeHead(card, (header.opMode || 'OpMode') + ' buttons', 'run on the robot');
    var groups = [];
    actions.forEach(function (action) {
      if (groups.indexOf(action.group) < 0) {
        groups.push(action.group);
      }
    });
    groups.forEach(function (group) {
      var row = document.createElement('div');
      row.className = 'action-row';
      var label = document.createElement('span');
      label.className = 'action-group';
      label.textContent = group;
      row.appendChild(label);
      actions.filter(function (action) { return action.group === group; }).forEach(function (action) {
        var button = smallButton(action.name.replace(group + ': ', ''), action.help || action.name, function () {
          api('/api/action', {name: action.name}).then(function () {
            toast(action.name);
          }).catch(function (error) { toast(error.message, true); });
        });
        row.appendChild(button);
      });
      card.appendChild(row);
    });
    return card;
  }

  function noticeHead(card, title, detail) {
    var head = document.createElement('div');
    head.className = 'notice-head';
    var name = document.createElement('b');
    name.textContent = title;
    head.appendChild(name);
    if (detail) {
      var extra = document.createElement('span');
      extra.className = 'hint';
      extra.textContent = detail;
      head.appendChild(extra);
    }
    var tools = document.createElement('span');
    tools.className = 'tools';
    head.appendChild(tools);
    card.appendChild(head);
    return tools;
  }

  function suggestionCard(suggestions) {
    var card = document.createElement('div');
    card.className = 'notice suggest';
    var tools = noticeHead(card, 'Suggested values', 'from auto-tune');
    var applyAll = smallButton('Apply all', 'Apply every suggestion (then Save to keep them)', function () {
      suggestions.reduce(function (chain, suggestion) {
        return chain.then(function () { return applySuggestion(suggestion, true); });
      }, Promise.resolve()).then(function () {
        toast('Applied ' + suggestions.length + ' values: Save to keep them');
        loadState();
        planChanged();
      });
    });
    applyAll.className = 'primary small';
    tools.appendChild(applyAll);
    tools.appendChild(smallButton('Dismiss', 'Forget all suggestions', function () {
      api('/api/suggestions/clear', {}).catch(function (error) { toast(error.message, true); });
    }));
    suggestions.forEach(function (suggestion) {
      var row = document.createElement('div');
      row.className = 'suggestion';
      var name = document.createElement('span');
      name.className = 'sg-id';
      name.textContent = suggestion.id;
      var item = tuning.items.get(suggestion.id);
      var values = document.createElement('span');
      values.className = 'sg-values mono';
      var current = item ? item.value : '?';
      if (/^-?[\d.]+(e-?\d+)?$/i.test(current)) {
        current = preciseNumber(parseFloat(current));
      }
      values.textContent = current + '  \u2192  ' + preciseNumber(suggestion.value);
      var reason = document.createElement('span');
      reason.className = 'sg-reason';
      reason.textContent = suggestion.reason || '';
      var buttons = document.createElement('span');
      buttons.className = 'tools';
      var apply = smallButton('Apply', 'Set ' + suggestion.id + ' to ' + suggestion.value, function () {
        applySuggestion(suggestion, false);
      });
      apply.className = 'primary small';
      buttons.appendChild(apply);
      buttons.appendChild(smallButton('\u2715', 'Dismiss', function () {
        api('/api/suggestions/clear', {id: suggestion.id}).catch(function (error) { toast(error.message, true); });
      }));
      row.appendChild(name);
      row.appendChild(buttons);
      row.appendChild(values);
      row.appendChild(reason);
      card.appendChild(row);
    });
    return card;
  }

  function applySuggestion(suggestion, quiet) {
    return api('/api/set', {id: suggestion.id, value: String(suggestion.value)}).then(function () {
      return api('/api/suggestions/clear', {id: suggestion.id});
    }).then(function () {
      if (!quiet) {
        toast(suggestion.id + ' = ' + preciseNumber(suggestion.value) + ': Save to keep it');
        loadState();
        planChanged();
      }
    }).catch(function (error) {
      toast(suggestion.id + ': ' + error.message, true);
    });
  }

  function checklistCard(checklist) {
    var card = document.createElement('div');
    card.className = 'notice checks';
    var counts = {PASS: 0, WARN: 0, FAIL: 0};
    checklist.items.forEach(function (item) {
      if (counts[item.status] !== undefined) {
        counts[item.status]++;
      }
    });
    var tools = noticeHead(card, checklist.title || 'Checklist',
      counts.PASS + ' pass \u00b7 ' + counts.WARN + ' warn \u00b7 ' + counts.FAIL + ' fail');
    tools.appendChild(smallButton('Clear', 'Remove this checklist', function () {
      api('/api/checklist/clear', {}).catch(function (error) { toast(error.message, true); });
    }));
    checklist.items.forEach(function (item) {
      var row = document.createElement('div');
      row.className = 'check-row ' + String(item.status).toLowerCase();
      var icon = document.createElement('span');
      icon.className = 'check-icon';
      icon.textContent = CHECK_ICONS[item.status] || '?';
      var name = document.createElement('span');
      name.className = 'check-name';
      name.textContent = item.name;
      var detail = document.createElement('span');
      detail.className = 'check-detail';
      detail.textContent = item.detail || '';
      row.appendChild(icon);
      row.appendChild(name);
      row.appendChild(detail);
      card.appendChild(row);
    });
    return card;
  }

  // ------------------------------------------------------------------ profiles and robot sync

  var sync = {differences: []};

  function loadProfiles() {
    return api('/api/profiles').then(function (reply) {
      renderProfiles(reply.profiles || []);
    }).catch(function () { /* no profile folder on this dashboard */ });
  }

  function renderProfiles(names) {
    var select = $('profileSelect');
    var previous = select.value;
    select.innerHTML = '';
    if (!names.length) {
      var none = document.createElement('option');
      none.value = '';
      none.textContent = 'no profiles yet';
      select.appendChild(none);
    }
    names.forEach(function (name) {
      var option = document.createElement('option');
      option.value = name;
      option.textContent = name;
      select.appendChild(option);
    });
    if (names.indexOf(previous) >= 0) {
      select.value = previous;
    }
  }

  function robotBase() {
    return ROBOT_URL.replace(/\/$/, '');
  }

  function compareWithRobot() {
    $('syncStatus').textContent = 'asking ' + robotBase().replace('http://', '') + '\u2026';
    return api('/api/robot/compare?robot=' + encodeURIComponent(robotBase())).then(function (reply) {
      sync.differences = reply.differences || [];
      var onlyHere = (reply.onlyLaptop || []).length;
      $('syncStatus').textContent = sync.differences.length
        ? sync.differences.length + ' different' + (onlyHere ? ', ' + onlyHere + ' only here' : '')
        : 'the robot has the same values' + (onlyHere ? ' (' + onlyHere + ' only here)' : '');
      renderSyncList();
    }).catch(function () {
      sync.differences = [];
      renderSyncList();
      $('syncStatus').textContent = 'robot not reachable: join its Wi-Fi';
    });
  }

  function renderSyncList() {
    var list = $('syncList');
    list.innerHTML = '';
    $('syncActions').classList.toggle('hidden', !sync.differences.length);
    if (!sync.differences.length) {
      return;
    }
    var head = document.createElement('div');
    head.className = 'sync-item head';
    var all = document.createElement('input');
    all.type = 'checkbox';
    all.checked = true;
    all.addEventListener('change', function () {
      list.querySelectorAll('input[data-id]').forEach(function (box) { box.checked = all.checked; });
    });
    head.appendChild(all);
    ['value', 'here', 'robot'].forEach(function (title) {
      var cell = document.createElement('span');
      cell.textContent = title;
      head.appendChild(cell);
    });
    list.appendChild(head);
    sync.differences.forEach(function (difference) {
      var row = document.createElement('label');
      row.className = 'sync-item';
      var box = document.createElement('input');
      box.type = 'checkbox';
      box.checked = true;
      box.dataset.id = difference.id;
      var id = document.createElement('span');
      id.className = 'sync-id';
      id.textContent = difference.id;
      id.title = difference.id;
      var here = document.createElement('span');
      here.className = 'mono';
      here.textContent = difference.laptop;
      var robot = document.createElement('span');
      robot.className = 'mono';
      robot.textContent = difference.robot;
      row.appendChild(box);
      row.appendChild(id);
      row.appendChild(here);
      row.appendChild(robot);
      list.appendChild(row);
    });
  }

  function syncCheckedIds() {
    return Array.prototype.slice.call(document.querySelectorAll('#syncList input[data-id]:checked'))
      .map(function (box) { return box.dataset.id; });
  }

  function pushOrPull(push) {
    var ids = syncCheckedIds();
    if (!ids.length) {
      toast('Tick the values first', true);
      return;
    }
    var parameters = {robot: robotBase(), ids: ids.join(',')};
    if (push) {
      parameters.save = $('syncSave').checked ? 'true' : 'false';
    }
    api(push ? '/api/robot/push' : '/api/robot/pull', parameters).then(function (reply) {
      var done = push ? reply.sent : reply.copied;
      var failed = reply.failed || [];
      toast((push ? 'Sent ' : 'Copied ') + done.length + ' values' + (failed.length ? ', ' + failed.length + ' failed' : '')
        + (push && reply.saved ? ' and saved on the robot' : ''), failed.length > 0);
      if (!push) {
        loadState();
        planChanged();
      }
      compareWithRobot();
    }).catch(function (error) { toast(error.message, true); });
  }

  function wireSync() {
    $('syncBox').addEventListener('toggle', function () {
      if ($('syncBox').open) {
        loadProfiles();
      }
    });
    $('profileLoad').addEventListener('click', function () {
      var name = $('profileSelect').value;
      if (!name) {
        toast('Save a profile first', true);
        return;
      }
      api('/api/profiles/load', {name: name}).then(function (reply) {
        toast('Profile "' + name + '": ' + reply.loaded + ' values (Save to keep them)');
        renderProfiles(reply.profiles || []);
        loadState();
        planChanged();
      }).catch(function (error) { toast(error.message, true); });
    });
    $('profileSave').addEventListener('click', function () {
      var name = prompt('Profile name (letters, digits, space, - and _):', $('profileSelect').value || 'competition');
      if (!name || !name.trim()) {
        return;
      }
      name = name.trim();
      api('/api/profiles/save', {name: name}).then(function (reply) {
        toast('Profile "' + name + '" saved (' + reply.saved + ' values)');
        renderProfiles(reply.profiles || []);
        $('profileSelect').value = name;
      }).catch(function (error) { toast(error.message, true); });
    });
    $('profileDelete').addEventListener('click', function () {
      var name = $('profileSelect').value;
      if (!name || !confirm('Delete the profile "' + name + '"?')) {
        return;
      }
      api('/api/profiles/delete', {name: name}).then(function (reply) {
        renderProfiles(reply.profiles || []);
        toast('Profile deleted');
      }).catch(function (error) { toast(error.message, true); });
    });
    if (!isLaptop) {
      $('syncTitleRobot').classList.add('hidden');
      return;
    }
    $('robotSync').classList.remove('hidden');
    $('syncCompare').addEventListener('click', compareWithRobot);
    $('syncPush').addEventListener('click', function () { pushOrPull(true); });
    $('syncPull').addEventListener('click', function () { pushOrPull(false); });
  }

  // ------------------------------------------------------------------ match logs (black box replay)

  var logView = {canvas: $('logCanvas'), wrap: $('logFieldWrap'), pixels: 0, ratio: 1, margin: 14, background: null};
  var logs = {
    list: [], listed: false, current: null, name: '', text: '', time: 0, playing: false, speed: 1,
    selected: JSON.parse(localStorage.getItem('baygo.logGraph') || '["robot/speed","flywheel/rpm"]'),
    rows: new Map(), signature: '', geometry: null, lastValuesTime: -1
  };

  function decodeText(text) {
    try {
      return decodeURIComponent(text);
    } catch (error) {
      return text;
    }
  }

  /** Reads a BAYGOLOG file (see MatchLog.java): values, texts, drawn paths and log lines over time. */
  function parseLog(text) {
    var lines = text.split(/\r?\n/);
    if (!lines.length || lines[0].indexOf('BAYGOLOG') !== 0) {
      throw new Error('not a BAYGO match log');
    }
    var keys = {};
    var log = {meta: {}, series: {}, texts: {}, paths: [], lines: [], duration: 0};
    for (var i = 1; i < lines.length; i++) {
      var line = lines[i];
      if (line.length < 3) {
        continue;
      }
      var parts = line.split(' ');
      var kind = line.charAt(0);
      if (kind === 'm') {
        log.meta[parts[1]] = decodeText(parts.slice(2).join(' '));
      } else if (kind === 'k') {
        keys[parts[1]] = line.substring(line.indexOf(' ', 2) + 1);
      } else if (kind === 'f') {
        var time = parseFloat(parts[1]);
        log.duration = Math.max(log.duration, time);
        for (var j = 2; j < parts.length; j++) {
          var equals = parts[j].indexOf('=');
          var key = equals > 0 ? keys[parts[j].substring(0, equals)] : undefined;
          var value = parseFloat(parts[j].substring(equals + 1));
          if (key !== undefined && isFinite(value)) {
            (log.series[key] = log.series[key] || []).push([time, value]);
          }
        }
      } else if (kind === 's') {
        var textKey = keys[parts[2]];
        if (textKey !== undefined) {
          (log.texts[textKey] = log.texts[textKey] || []).push([parseFloat(parts[1]), decodeText(parts.slice(3).join(' '))]);
        }
      } else if (kind === 'p') {
        var numbers = (parts[2] || '').split(',').map(parseFloat).filter(isFinite);
        log.paths.push([parseFloat(parts[1]), numbers]);
      } else if (kind === 'l') {
        log.lines.push([parseFloat(parts[1]), decodeText(parts.slice(2).join(' '))]);
      }
    }
    log.keys = Object.keys(log.series).concat(Object.keys(log.texts).filter(function (key) {
      return !log.series[key];
    })).sort();
    log.trail = [];
    if (log.series['robot/x'] && log.series['robot/y']) {
      for (var t = 0; t <= log.duration + 1e-9; t += 0.05) {
        var x = seriesAt(log.series['robot/x'], t);
        var y = seriesAt(log.series['robot/y'], t);
        if (x !== undefined && y !== undefined) {
          log.trail.push([t, x, y]);
        }
      }
    }
    return log;
  }

  /** The last sample at or before a time (undefined before the first one). */
  function seriesAt(samples, time) {
    if (!samples || !samples.length || samples[0][0] > time) {
      return undefined;
    }
    var low = 0;
    var high = samples.length - 1;
    while (low < high) {
      var middle = (low + high + 1) >> 1;
      if (samples[middle][0] <= time) {
        low = middle;
      } else {
        high = middle - 1;
      }
    }
    return samples[low][1];
  }

  function logValueAt(key, time) {
    var log = logs.current;
    if (log.series[key]) {
      return seriesAt(log.series[key], time);
    }
    return seriesAt(log.texts[key], time);
  }

  function refreshLogs() {
    logs.listed = true;
    return api('/api/logs').then(function (reply) {
      logs.list = reply.logs || [];
      renderLogList(reply.folder || '');
    }).catch(function (error) {
      $('logList').textContent = 'Could not list the logs: ' + error.message;
    });
  }

  function logTitle(name) {
    var match = /^(\d{4})(\d{2})(\d{2})-(\d{2})(\d{2})(\d{2})_(.*)\.baygolog$/.exec(name);
    if (!match) {
      return {when: '', what: name};
    }
    return {when: match[3] + '/' + match[2] + ' ' + match[4] + ':' + match[5], what: match[7].replace(/-/g, ' ')};
  }

  function renderLogList(folder) {
    var root = $('logList');
    root.innerHTML = '';
    if (!logs.list.length) {
      var empty = document.createElement('div');
      empty.className = 'empty';
      empty.textContent = 'No match logs yet. Every OpMode that runs is recorded here'
        + (isLaptop ? ' (on the laptop: practice runs; the robot keeps its own).' : '.');
      root.appendChild(empty);
      return;
    }
    logs.list.forEach(function (item) {
      var row = document.createElement('div');
      row.className = 'log-item' + (item.name === logs.name ? ' selected' : '');
      var title = logTitle(item.name);
      var when = document.createElement('span');
      when.className = 'mono muted';
      when.textContent = title.when;
      var what = document.createElement('b');
      what.textContent = title.what;
      var size = document.createElement('span');
      size.className = 'muted';
      size.textContent = item.recording ? 'recording' : Math.max(1, Math.round(item.size / 1024)) + ' KB';
      var tools = document.createElement('span');
      tools.className = 'tools';
      tools.appendChild(smallButton('\u2715', 'Delete this log', function () {
        if (confirm('Delete ' + item.name + '?')) {
          api('/api/logs/delete', {name: item.name}).then(refreshLogs).catch(function (error) { toast(error.message, true); });
        }
      }));
      row.appendChild(when);
      row.appendChild(what);
      row.appendChild(size);
      row.appendChild(tools);
      row.title = folder ? folder + '\\' + item.name : item.name;
      row.addEventListener('click', function () { openLog(item.name); });
      root.appendChild(row);
    });
  }

  function openLog(name) {
    return fetch('/api/logs/get?name=' + encodeURIComponent(name), {cache: 'no-store'}).then(function (response) {
      if (!response.ok) {
        throw new Error('log not found');
      }
      return response.text();
    }).then(function (text) {
      showLog(name, text);
    }).catch(function (error) { toast(error.message, true); });
  }

  function showLog(name, text) {
    try {
      logs.current = parseLog(text);
    } catch (error) {
      toast(error.message, true);
      return;
    }
    logs.name = name;
    logs.text = text;
    logs.time = 0;
    logs.signature = '';
    logs.lastValuesTime = -1;
    document.querySelectorAll('.log-item').forEach(function (row, index) {
      row.classList.toggle('selected', logs.list[index] && logs.list[index].name === name);
    });
    var log = logs.current;
    $('logInfo').innerHTML = '';
    var big = document.createElement('span');
    big.className = 'big';
    big.textContent = log.duration.toFixed(1) + ' s';
    var parts = document.createElement('span');
    parts.className = 'parts';
    parts.textContent = (log.meta.opMode || name) + (log.meta.started ? ' \u00b7 ' + log.meta.started.replace('T', ' ') : '')
      + ' \u00b7 ' + log.keys.length + ' values \u00b7 ' + log.lines.length + ' log lines';
    $('logInfo').appendChild(big);
    $('logInfo').appendChild(parts);
    renderLogLegend();
    setLogPlaying(true);
    scheduleDraw();
  }

  function renderLogValues() {
    var log = logs.current;
    var container = $('logValues');
    if (!log) {
      container.innerHTML = '';
      return;
    }
    if (logs.signature !== logs.name) {
      logs.signature = logs.name;
      container.innerHTML = '';
      logs.rows.clear();
      var lastGroup = null;
      log.keys.forEach(function (key) {
        var slash = key.indexOf('/');
        var group = slash > 0 ? key.substring(0, slash) : '';
        if (group !== lastGroup && group) {
          var title = document.createElement('div');
          title.className = 'vgroup';
          title.textContent = group;
          container.appendChild(title);
        }
        lastGroup = group;
        var row = document.createElement('div');
        row.className = 'vrow';
        var name = document.createElement('span');
        name.className = 'vkey';
        name.textContent = slash > 0 ? key.substring(slash + 1) : key;
        name.title = key;
        var value = document.createElement('span');
        value.className = 'vval';
        if (log.series[key]) {
          value.addEventListener('click', function () { toggleLogKey(key); });
        }
        row.appendChild(name);
        row.appendChild(value);
        container.appendChild(row);
        logs.rows.set(key, {row: row, value: value});
      });
    }
    logs.rows.forEach(function (entry, key) {
      var value = logValueAt(key, logs.time);
      entry.value.textContent = value === undefined ? '-' : typeof value === 'number' ? formatNumber(value) : String(value);
      entry.value.className = 'vval' + (typeof value === 'number' ? ' num' : '');
      entry.row.classList.toggle('graphed', logs.selected.indexOf(key) >= 0);
    });
  }

  function toggleLogKey(key) {
    var index = logs.selected.indexOf(key);
    if (index >= 0) {
      logs.selected.splice(index, 1);
    } else {
      logs.selected.push(key);
      if (logs.selected.length > COLORS.length) {
        logs.selected.shift();
      }
    }
    localStorage.setItem('baygo.logGraph', JSON.stringify(logs.selected));
    renderLogLegend();
    logs.lastValuesTime = -1;
    scheduleDraw();
  }

  function renderLogLegend() {
    var legend = $('logLegend');
    legend.innerHTML = '';
    if (!logs.current) {
      return;
    }
    logs.selected.forEach(function (key, index) {
      if (!logs.current.series[key]) {
        return;
      }
      var item = document.createElement('div');
      item.className = 'legend-item';
      item.title = 'remove';
      var swatch = document.createElement('span');
      swatch.className = 'swatch';
      swatch.style.background = COLORS[index % COLORS.length];
      var name = document.createElement('span');
      name.textContent = key;
      var value = document.createElement('span');
      value.className = 'val';
      value.dataset.logKey = key;
      item.appendChild(swatch);
      item.appendChild(name);
      item.appendChild(value);
      item.addEventListener('click', function () { toggleLogKey(key); });
      legend.appendChild(item);
    });
  }

  function drawLogField() {
    var context = beginView(logView);
    if (!context) {
      return;
    }
    var log = logs.current;
    if (!log) {
      drawCanvasMessage(context, logView.pixels, 'Pick a match log on the left');
      $('logClock').textContent = '0.0 s';
      $('logNow').textContent = '';
      return;
    }
    var scale = viewScale(logView);
    var path = null;
    log.paths.forEach(function (entry) {
      if (entry[0] <= logs.time) {
        path = entry[1];
      }
    });
    if (path && path.length >= 4) {
      context.save();
      context.strokeStyle = '#38bdf8';
      context.lineWidth = Math.max(1.5, 0.6 * scale);
      context.beginPath();
      for (var i = 0; i + 1 < path.length; i += 2) {
        var point = toScreen(logView, path[i], path[i + 1]);
        if (i === 0) {
          context.moveTo(point[0], point[1]);
        } else {
          context.lineTo(point[0], point[1]);
        }
      }
      context.stroke();
      context.restore();
    }
    if (log.trail.length) {
      drawTrail(context, logView, log.trail, Infinity, 'rgba(242, 194, 48, 0.25)', Math.max(1.2, 0.3 * scale));
      drawTrail(context, logView, log.trail, logs.time, '#F2C230', Math.max(1.6, 0.45 * scale));
      var x = seriesAt(log.series['robot/x'], logs.time);
      var y = seriesAt(log.series['robot/y'], logs.time);
      var heading = seriesAt(log.series['robot/heading'], logs.time) || 0;
      if (x !== undefined && y !== undefined) {
        drawRobot(context, logView, x, y, heading * Math.PI / 180, 18, '#F2C230', '#18181A', scale);
      }
    } else {
      drawCanvasMessage(context, logView.pixels, 'No robot position in this log (robot/x, robot/y)');
    }
    $('logClock').textContent = logs.time.toFixed(1) + ' s';
    var lastLine = '';
    log.lines.forEach(function (line) {
      if (line[0] <= logs.time) {
        lastLine = line[1];
      }
    });
    $('logNow').textContent = lastLine;
  }

  function drawTrail(context, view, trail, until, color, width) {
    context.save();
    context.strokeStyle = color;
    context.lineWidth = width;
    context.lineJoin = 'round';
    context.beginPath();
    var started = false;
    for (var i = 0; i < trail.length && trail[i][0] <= until; i++) {
      var point = toScreen(view, trail[i][1], trail[i][2]);
      if (!started) {
        context.moveTo(point[0], point[1]);
        started = true;
      } else {
        context.lineTo(point[0], point[1]);
      }
    }
    context.stroke();
    context.restore();
  }

  function drawLogTimeline() {
    var prepared = prepareCanvas($('logTimeline'));
    var log = logs.current;
    if (!prepared) {
      return;
    }
    var context = prepared.context;
    var width = prepared.width;
    var height = prepared.height;
    if (!log) {
      context.fillStyle = '#64748b';
      context.font = '12px system-ui, Segoe UI, sans-serif';
      context.textAlign = 'center';
      context.fillText('Open a log to replay it', width / 2, height / 2);
      return;
    }
    var left = 16;
    var right = 16;
    var top = 14;
    var bottom = 22;
    var duration = Math.max(1, log.duration);
    var x = function (time) { return left + time / duration * (width - left - right); };
    logs.geometry = {left: left, right: right, width: width, duration: duration};
    context.font = '11px ui-monospace, Consolas, monospace';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    var tick = [1, 2, 5, 10, 15, 30, 60, 120, 300, 600].filter(function (step) {
      return step / duration * (width - left - right) >= 46;
    })[0] || 600;
    for (var second = 0; second <= duration; second += tick) {
      context.fillStyle = '#64748b';
      context.fillText(second + ' s', x(second), height - 10);
      context.strokeStyle = 'rgba(148, 163, 184, 0.10)';
      context.beginPath();
      context.moveTo(x(second), top);
      context.lineTo(x(second), height - bottom);
      context.stroke();
    }
    var plotTop = top + 6;
    var plotHeight = height - bottom - plotTop - 4;
    logs.selected.forEach(function (key, index) {
      var samples = log.series[key];
      if (!samples || !samples.length) {
        return;
      }
      var minimum = Infinity;
      var maximum = -Infinity;
      samples.forEach(function (sample) {
        minimum = Math.min(minimum, sample[1]);
        maximum = Math.max(maximum, sample[1]);
      });
      if (minimum === maximum) {
        minimum -= 1;
        maximum += 1;
      }
      var y = function (value) { return plotTop + plotHeight - (value - minimum) / (maximum - minimum) * plotHeight; };
      context.strokeStyle = COLORS[index % COLORS.length];
      context.lineWidth = 1.6;
      context.beginPath();
      var previous = null;
      samples.forEach(function (sample) {
        if (previous === null) {
          context.moveTo(x(sample[0]), y(sample[1]));
        } else {
          context.lineTo(x(sample[0]), y(previous));
          context.lineTo(x(sample[0]), y(sample[1]));
        }
        previous = sample[1];
      });
      context.lineTo(x(duration), y(previous));
      context.stroke();
    });
    log.lines.forEach(function (line) {
      context.strokeStyle = 'rgba(56, 189, 248, 0.55)';
      context.lineWidth = 1;
      context.beginPath();
      context.moveTo(x(line[0]), top);
      context.lineTo(x(line[0]), top + 6);
      context.stroke();
    });
    context.strokeStyle = '#f8fafc';
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(x(logs.time), top - 4);
    context.lineTo(x(logs.time), height - bottom);
    context.stroke();
    document.querySelectorAll('#logLegend .val').forEach(function (element) {
      var value = seriesAt(log.series[element.dataset.logKey], logs.time);
      element.textContent = value === undefined ? '-' : formatNumber(value);
    });
    if (Math.abs(logs.lastValuesTime - logs.time) > 0.04 || logs.lastValuesTime < 0) {
      logs.lastValuesTime = logs.time;
      renderLogValues();
    }
  }

  function logSeek(event) {
    if (!logs.geometry || !logs.current) {
      return;
    }
    var rect = $('logTimeline').getBoundingClientRect();
    var geometry = logs.geometry;
    var fraction = (event.clientX - rect.left - geometry.left) / (geometry.width - geometry.left - geometry.right);
    logs.time = Math.max(0, Math.min(logs.current.duration, fraction * geometry.duration));
    scheduleDraw();
  }

  function setLogPlaying(playing) {
    logs.playing = playing && !!logs.current;
    $('logPlay').textContent = logs.playing ? 'Pause' : 'Play';
    if (logs.playing && logs.time >= logs.current.duration - 0.01) {
      logs.time = 0;
    }
    startLoop();
  }

  function wireLogs() {
    $('logRefresh').addEventListener('click', refreshLogs);
    $('logOpen').addEventListener('click', function () { $('logFile').click(); });
    $('logFile').addEventListener('change', function () {
      var file = $('logFile').files[0];
      if (!file) {
        return;
      }
      var reader = new FileReader();
      reader.onload = function () {
        showLog(file.name, String(reader.result));
        $('logFile').value = '';
      };
      reader.readAsText(file);
    });
    $('logPlay').addEventListener('click', function () { setLogPlaying(!logs.playing); });
    $('logRestart').addEventListener('click', function () {
      logs.time = 0;
      setLogPlaying(true);
    });
    $('logSpeed').addEventListener('change', function () { logs.speed = parseFloat($('logSpeed').value); });
    $('logDownload').addEventListener('click', function () {
      if (!logs.current) {
        toast('Open a log first', true);
        return;
      }
      var file = new Blob([logs.text], {type: 'text/plain'});
      var link = document.createElement('a');
      link.href = URL.createObjectURL(file);
      link.download = /\.baygolog$/.test(logs.name) ? logs.name : logs.name + '.baygolog';
      document.body.appendChild(link);
      link.click();
      document.body.removeChild(link);
      setTimeout(function () { URL.revokeObjectURL(link.href); }, 2000);
    });
    var dragging = false;
    $('logTimeline').addEventListener('pointerdown', function (event) {
      dragging = true;
      logSeek(event);
      event.preventDefault();
    });
    window.addEventListener('pointermove', function (event) {
      if (dragging) {
        logSeek(event);
      }
    });
    window.addEventListener('pointerup', function () { dragging = false; });
    $('logCanvas').addEventListener('mousemove', function (event) {
      var point = pointerField(logView, event);
      $('logCursor').textContent = 'x ' + point[0].toFixed(1) + '   y ' + point[1].toFixed(1);
    });
  }

  // ------------------------------------------------------------------ driver practice (laptop app)

  var practiceView = {canvas: $('prCanvas'), wrap: $('prFieldWrap'), pixels: 0, ratio: 1, margin: 14, background: null, turn: 0};
  var practice = {available: false, running: false, timer: null, keys: {}, pad: null, sending: false, hudSignature: '',
    alliance: null};

  /**
   * Normally the practice field looks like every other tab and the sticks follow the screen (up =
   * up). Driver's view (optional) turns the field so your alliance wall is at the bottom and the
   * sticks drive like at the driver station.
   */
  function applyPracticeTurn() {
    var alliance = practice.running && practice.alliance ? practice.alliance : $('prAlliance').value;
    var turn = $('prDriverView').checked ? (alliance === 'BLUE' ? 3 : 1) : 0;
    if (practiceView.turn !== turn) {
      practiceView.turn = turn;
      practiceView.background = null;
      scheduleDraw();
    }
  }
  // Keyboard keys -> standard gamepad buttons (A0 B1 X2 Y3 LB4 RB5 LT6 RT7 Back8 Start9 L3 10 R3 11
  // Up12 Down13 Left14 Right15).
  var KEY_BUTTONS = {
    KeyR: 4, KeyT: 4, Space: 7, KeyF: 6, ShiftLeft: 5, ShiftRight: 5, Digit1: 0, Digit2: 1, Digit3: 2, Digit4: 3,
    Digit5: 10, KeyK: 10, Digit6: 11, KeyG: 8, ArrowUp: 12, ArrowDown: 13, ArrowLeft: 14, ArrowRight: 15
  };

  function initPractice() {
    return api('/api/practice').then(function (reply) {
      practice.available = !!reply.available;
      $('tabPractice').classList.toggle('hidden', !practice.available);
      if (practice.available) {
        loadChallenges();
      }
      if (practice.available && (query.get('tab') || localStorage.getItem('baygo.tab')) === 'practice') {
        showTab('practice');
      }
      setPracticeRunning(!!reply.running);
    }).catch(function () { /* robot dashboards have no practice */ });
  }

  function connectedPad() {
    var pads = navigator.getGamepads ? navigator.getGamepads() : [];
    for (var i = 0; i < pads.length; i++) {
      if (pads[i] && pads[i].connected) {
        return pads[i];
      }
    }
    return null;
  }

  function readPracticeInput() {
    var axes = [0, 0, 0, 0];
    var buttons = [];
    for (var b = 0; b < 17; b++) {
      buttons.push(0);
    }
    var pad = connectedPad();
    if (pad) {
      for (var a = 0; a < Math.min(4, pad.axes.length); a++) {
        axes[a] = Math.round(pad.axes[a] * 1000) / 1000;
      }
      for (var i = 0; i < Math.min(17, pad.buttons.length); i++) {
        var button = pad.buttons[i];
        buttons[i] = Math.round((button.value || (button.pressed ? 1 : 0)) * 100) / 100;
      }
    }
    var keys = practice.keys;
    if (keys.KeyW) {
      axes[1] = -1;
    }
    if (keys.KeyS) {
      axes[1] = 1;
    }
    if (keys.KeyA) {
      axes[0] = -1;
    }
    if (keys.KeyD) {
      axes[0] = 1;
    }
    if (keys.KeyQ) {
      axes[2] = -1;
    }
    if (keys.KeyE) {
      axes[2] = 1;
    }
    Object.keys(KEY_BUTTONS).forEach(function (code) {
      if (keys[code]) {
        buttons[KEY_BUTTONS[code]] = 1;
      }
    });
    practice.pad = pad;
    return {axes: axes, buttons: buttons};
  }

  function updatePadStatus() {
    var pad = practice.pad || connectedPad();
    $('prPad').textContent = pad
      ? 'Gamepad: ' + pad.id.replace(/\s*\(.*$/, '') + (pad.mapping === 'standard' ? '' : ' (not a standard layout)')
      : 'No gamepad yet: plug one into this laptop and press a button, or use the keyboard.';
    $('prPad').classList.toggle('ok', !!pad);
  }

  function sendPracticeInput() {
    if (!practice.running || practice.sending) {
      return;
    }
    var state = readPracticeInput();
    practice.sending = true;
    api('/api/practice/input', {state: JSON.stringify(state)}).then(function (reply) {
      practice.sending = false;
      if (!reply.running) {
        setPracticeRunning(false);
        var values = telemetry.values || {};
        if (reply.result && reply.result !== 'Time!') {
          toast(reply.result);
          challenges.latest = {id: practice.challenge, driver: practice.driver};
          loadChallenges();
        } else {
          toast('Time! ' + (values['practice/scored'] || 0) + ' balls scored, ' + (values['practice/tips'] || 0) + ' TIPs');
        }
      }
    }, function () {
      practice.sending = false;
    });
  }

  function setPracticeRunning(running) {
    practice.running = running;
    $('prStart').textContent = running ? 'Restart' : startLabel();
    $('prStop').disabled = !running;
    clearInterval(practice.timer);
    practice.timer = running ? setInterval(sendPracticeInput, 40) : null;
    updatePadStatus();
  }

  function formatClock(seconds) {
    var whole = Math.max(0, Math.ceil(seconds));
    return Math.floor(whole / 60) + ':' + ('0' + (whole % 60)).slice(-2);
  }

  // Spot buttons: drive there by itself and lock (press the same button again to drive yourself).
  function spotTile(values) {
    var state = values['lock/state'] || 'OFF';
    if (state === 'OFF') {
      return ['Spot lock', 'off', ''];
    }
    var spot = values['lock/spot'] || '-';
    var label = state === 'LOCKED' ? 'locked' : state === 'GOING' ? 'going' : 'blocked';
    return ['Spot ' + label, spot, (state === 'LOCKED' ? 'ok' : state === 'BLOCKED' ? 'bad' : 'warn') + ' compact'];
  }

  /** HEALTHCARE (green, normal driving) or KARATE (red: defense, the stance). */
  function chipTile(values) {
    var chip = values['drive/chip'] || 'HEALTHCARE';
    var karate = chip === 'KARATE';
    return ['Chip (L3 / K)', karate ? 'KARATE' : 'HEALTHCARE', (karate ? 'karate' : 'healthcare') + ' compact'];
  }

  function renderPracticeHud() {
    var values = telemetry.values || {};
    var time = typeof values['practice/time'] === 'number' ? values['practice/time'] : 120;
    var ready = values['shooter/ready'] === true;
    var tiles = [
      ['Time left', formatClock(time), time <= 20 ? 'warn' : ''],
      ['Balls scored', values['practice/scored'] || 0, ''],
      ['TIPs', values['practice/tips'] || 0, ''],
      ['Loaded', values['practice/loaded'] || 0, ''],
      ['Shot', ready ? 'READY' : (values['shooter/why'] || '-'), ready ? 'ok' : 'bad'],
      ['CELL up', values['hive/upCell'] || '-', ''],
      spotTile(values),
      chipTile(values)
    ];
    var care = baymax.care;
    if (care) {
      tiles.push(['BAYMAX', care.pain + '/10', painClass(care.pain) + ' compact']);
    }
    var running = challenges.byId[values['practice/challenge']];
    if (running && running.id !== 'FREE') {
      tiles.unshift([running.label, values['practice/progress'] || '-', 'challenge']);
    }
    var defense = values['practice/defense'];
    if (defense && defense !== 'OFF') {
      var pushed = typeof values['practice/pushedOff'] === 'number' ? values['practice/pushedOff'] : 0;
      tiles.push(['Defense', defense === 'PUSHING' ? 'pushing!' : defense.replace('_', ' ').toLowerCase(),
        (defense === 'PUSHING' ? 'warn' : '') + ' compact']);
      tiles.push(['Pushed off a lock', pushed.toFixed(1) + ' in', pushed > 2 ? 'bad' : pushed > 0.75 ? 'warn' : 'ok']);
    }
    var spotButtons = values['practice/spotButtons'];
    if (spotButtons && $('prSpotButtons').textContent !== spotButtons) {
      $('prSpotButtons').textContent = spotButtons;
    }
    var signature = JSON.stringify(tiles);
    $('prClock').textContent = formatClock(time);
    $('prMessage').textContent = values['practice/message'] || (practice.running ? '' : 'press Start, then drive');
    if (signature === practice.hudSignature) {
      return;
    }
    practice.hudSignature = signature;
    var hud = $('prHud');
    hud.innerHTML = '';
    tiles.forEach(function (tile) {
      var box = document.createElement('div');
      box.className = 'hud-tile ' + tile[2];
      var label = document.createElement('span');
      label.textContent = tile[0];
      var value = document.createElement('b');
      value.textContent = tile[1];
      box.appendChild(label);
      box.appendChild(value);
      hud.appendChild(box);
    });
  }

  function drawPracticeField() {
    var context = beginView(practiceView);
    if (!context) {
      return;
    }
    var order = Object.keys(liveLayers).filter(function (name) { return name !== 'path' && name !== 'robot'; });
    ['path', 'robot'].forEach(function (name) {
      if (liveLayers[name]) {
        order.push(name);
      }
    });
    order.forEach(function (name) {
      (liveLayers[name] || []).forEach(function (shape) { drawShape(context, shape, practiceView); });
    });
    if (!practice.running && !liveLayers.robot) {
      drawCanvasMessage(context, practiceView.pixels, 'Press Start, then drive with the gamepad or W A S D');
    }
  }

  function wirePractice() {
    $('prDriverView').checked = localStorage.getItem('baygo.practiceDriverView') === 'on';
    $('prDriverView').addEventListener('change', function () {
      localStorage.setItem('baygo.practiceDriverView', $('prDriverView').checked ? 'on' : 'off');
      applyPracticeTurn();
      if (practice.running) {
        api('/api/practice/view', {driverView: $('prDriverView').checked ? 'true' : 'false'}).catch(function () {});
      }
      $('prCanvas').focus();
    });
    $('prDefense').checked = localStorage.getItem('baygo.practiceDefense') === 'on';
    $('prDefense').addEventListener('change', function () {
      localStorage.setItem('baygo.practiceDefense', $('prDefense').checked ? 'on' : 'off');
      if (practice.running) {
        api('/api/practice/defense', {on: $('prDefense').checked ? 'true' : 'false'}).catch(function () {});
      }
      $('prCanvas').focus();
    });
    $('prAlliance').addEventListener('change', applyPracticeTurn);
    applyPracticeTurn();
    $('prStart').addEventListener('click', function () {
      var alliance = $('prAlliance').value;
      var chosen = challenges.byId[$('prChallenge').value];
      var driver = $('prDriver').value.trim();
      api('/api/practice/start', {alliance: alliance, driverView: $('prDriverView').checked ? 'true' : 'false',
        defense: $('prDefense').checked ? 'true' : 'false', challenge: chosen ? chosen.id : 'FREE',
        driver: driver}).then(function () {
        practice.alliance = alliance;
        practice.challenge = chosen ? chosen.id : 'FREE';
        practice.driver = driver || 'Driver';
        setPracticeRunning(true);
        applyPracticeTurn();
        $('prCanvas').focus();
        toast(chosen && chosen.id !== 'FREE' ? chosen.label + ': go!' : 'Practice started: drive!');
      }).catch(function (error) { toast(error.message, true); });
    });
    wireChallenges();
    $('prStop').addEventListener('click', function () {
      api('/api/practice/stop', {}).then(function () { setPracticeRunning(false); }).catch(function (error) { toast(error.message, true); });
    });
    window.addEventListener('gamepadconnected', function () {
      updatePadStatus();
      toast('Gamepad connected');
    });
    window.addEventListener('gamepaddisconnected', updatePadStatus);
    window.addEventListener('keydown', function (event) {
      if (currentTab !== 'practice' || ['INPUT', 'SELECT', 'TEXTAREA'].indexOf(document.activeElement.tagName) >= 0) {
        return;
      }
      if (/^(Key[WASDQERFGTK]|Digit[1-6]|Space|Arrow\w+|Shift\w+)$/.test(event.code)) {
        practice.keys[event.code] = true;
        event.preventDefault();
      }
    });
    window.addEventListener('keyup', function (event) {
      delete practice.keys[event.code];
    });
    window.addEventListener('blur', function () { practice.keys = {}; });
  }

  // ------------------------------------------------------------------ practice: driver challenges and leaderboards

  var challenges = {list: [], byId: {}, latest: null};
  var MONTHS = ['Jan', 'Feb', 'Mar', 'Apr', 'May', 'Jun', 'Jul', 'Aug', 'Sep', 'Oct', 'Nov', 'Dec'];

  function loadChallenges() {
    return api('/api/practice/challenges').then(showChallenges).catch(function () { /* robot dashboards have no practice */ });
  }

  function showChallenges(reply) {
    challenges.list = reply.challenges || [];
    challenges.byId = {};
    challenges.list.forEach(function (challenge) { challenges.byId[challenge.id] = challenge; });
    var select = $('prChallenge');
    var wanted = select.value && select.value !== 'FREE' ? select.value
      : (localStorage.getItem('baygo.practiceChallenge') || 'FREE');
    select.innerHTML = '';
    challenges.list.forEach(function (challenge) {
      var option = document.createElement('option');
      option.value = challenge.id;
      option.textContent = challenge.id === 'FREE' ? 'Free practice (2:00)' : challenge.label;
      select.appendChild(option);
    });
    select.value = challenges.byId[wanted] ? wanted : 'FREE';
    describeChallenge();
  }

  function startLabel() {
    var chosen = challenges.byId[$('prChallenge').value];
    return !chosen || chosen.id === 'FREE' ? 'Start a 2:00 TeleOp' : 'Start: ' + chosen.label;
  }

  function formatChallengeResult(challenge, value) {
    return challenge.unit === 's' ? Number(value).toFixed(1) + ' s' : Math.round(value) + ' ' + challenge.unit;
  }

  function shortDay(millis) {
    var date = new Date(millis);
    return isNaN(date.getTime()) ? '' : MONTHS[date.getMonth()] + ' ' + date.getDate();
  }

  function describeChallenge() {
    var chosen = challenges.byId[$('prChallenge').value];
    var help = chosen ? chosen.help : '';
    if (chosen && chosen.id !== 'FREE') {
      help += ' (' + Math.round(chosen.seconds) + ' s' + (chosen.defense ? ', defense robot on)' : ', no defense robot)');
    }
    $('prChallengeHelp').textContent = help;
    if (!practice.running) {
      $('prStart').textContent = startLabel();
    }
    renderChallengeBoard();
  }

  function renderChallengeBoard() {
    var chosen = challenges.byId[$('prChallenge').value];
    var box = $('prBoardBox');
    box.classList.toggle('hidden', !chosen || chosen.id === 'FREE');
    if (!chosen || chosen.id === 'FREE') {
      return;
    }
    $('prBoardTitle').textContent = 'Leaderboard: ' + chosen.label + (chosen.lowerIsBetter ? ' (fastest)' : ' (most)');
    var board = chosen.board || [];
    var table = $('prBoard');
    table.innerHTML = '';
    $('prBoardEmpty').classList.toggle('hidden', board.length > 0);
    $('prBoardClear').disabled = board.length === 0;
    var newest = 0;
    board.forEach(function (entry) { newest = Math.max(newest, entry.when || 0); });
    var latest = challenges.latest && challenges.latest.id === chosen.id;
    board.forEach(function (entry, index) {
      var row = table.insertRow();
      row.className = (index === 0 ? 'first' : '') + (latest && entry.when === newest ? ' latest' : '');
      var cells = [
        ['place', String(index + 1)],
        ['driver', entry.driver || 'Driver'],
        ['result', formatChallengeResult(chosen, entry.result)],
        ['when', (entry.alliance ? entry.alliance + ' ' : '') + shortDay(entry.when)]
      ];
      cells.forEach(function (cell) {
        var td = row.insertCell();
        td.className = cell[0];
        td.textContent = cell[1];
      });
    });
  }

  function wireChallenges() {
    $('prDriver').value = localStorage.getItem('baygo.practiceDriver') || '';
    $('prDriver').addEventListener('change', function () {
      localStorage.setItem('baygo.practiceDriver', $('prDriver').value.trim());
    });
    $('prChallenge').addEventListener('change', function () {
      localStorage.setItem('baygo.practiceChallenge', $('prChallenge').value);
      challenges.latest = null;
      describeChallenge();
    });
    $('prBoardClear').addEventListener('click', function () {
      var chosen = challenges.byId[$('prChallenge').value];
      if (!chosen || !window.confirm('Clear the ' + chosen.label + ' leaderboard?')) {
        return;
      }
      api('/api/practice/challenges/clear', {challenge: chosen.id}).then(function (reply) {
        showChallenges(reply);
        toast('Leaderboard cleared');
      }).catch(function (error) { toast(error.message, true); });
    });
  }

  // ------------------------------------------------------------------ visualizer: markers, actions, routing, auto export

  var MARKER_NAMES = ['SPIN_UP', 'SPIN_DOWN', 'INTAKE_ON', 'INTAKE_OFF', 'HIVE_TIPPED'];
  var ACTION_SECONDS = {PICKUP: 0.8, WAIT: 1, WAIT_UNTIL: 20};
  var ACTION_COLORS = {SHOOT: '#ef4444', PICKUP: '#22c55e', WAIT: '#94a3b8', WAIT_UNTIL: '#94a3b8'};

  function choiceSelect(options, value, onChange) {
    var select = document.createElement('select');
    select.className = 'small-select';
    options.forEach(function (option) {
      var element = document.createElement('option');
      element.value = option;
      element.textContent = option.replace(/_/g, ' ').toLowerCase();
      select.appendChild(element);
    });
    select.value = value;
    select.addEventListener('change', function () { onChange(select.value); });
    select.addEventListener('click', function (event) { event.stopPropagation(); });
    return select;
  }

  function fractionInput(value, step, min, max, onChange) {
    var input = document.createElement('input');
    input.type = 'number';
    input.step = step;
    input.min = min;
    input.max = max;
    input.value = Math.round(value * 100) / 100;
    input.addEventListener('change', function () {
      var number = parseFloat(input.value);
      if (isFinite(number)) {
        onChange(Math.max(min, Math.min(max, number)));
      }
    });
    return input;
  }

  /** Markers (while driving the segment) and actions (after it) of one segment card. */
  function stepEditor(segment) {
    var box = document.createElement('div');
    box.className = 'v-steps';
    var bar = document.createElement('div');
    bar.className = 'v-controls';
    bar.appendChild(smallButton('+ marker', 'Do something at a point of this segment (spin up, intake...)', function () {
      segment.markers = segment.markers || [];
      if (segment.markers.length >= 6) {
        toast('6 markers per segment at most', true);
        return;
      }
      segment.markers.push({t: 0.5, name: 'INTAKE_ON'});
      renderSketchEditor();
      sketchChanged(0);
    }));
    bar.appendChild(smallButton('+ action', 'Shoot, pick up or wait when this segment ends', function () {
      segment.actions = segment.actions || [];
      if (segment.actions.length >= 6) {
        toast('6 actions per segment at most', true);
        return;
      }
      segment.actions.push({kind: 'SHOOT'});
      renderSketchEditor();
      sketchChanged(0);
    }));
    box.appendChild(bar);
    (segment.markers || []).forEach(function (marker, index) {
      var row = document.createElement('div');
      row.className = 'v-item marker';
      var tag = document.createElement('span');
      tag.className = 'v-tag';
      tag.textContent = 'at t';
      row.appendChild(tag);
      row.appendChild(fractionInput(marker.t, 0.05, 0, 1, function (value) {
        marker.t = value;
        sketchChanged();
      }));
      row.appendChild(choiceSelect(MARKER_NAMES, marker.name, function (value) {
        marker.name = value;
        sketchChanged(0);
      }));
      row.appendChild(smallButton('\u2715', 'Remove the marker', function () {
        segment.markers.splice(index, 1);
        renderSketchEditor();
        sketchChanged(0);
      }));
      box.appendChild(row);
    });
    (segment.actions || []).forEach(function (action, index) {
      var row = document.createElement('div');
      row.className = 'v-item action';
      var tag = document.createElement('span');
      tag.className = 'v-tag';
      tag.textContent = 'then';
      row.appendChild(tag);
      row.appendChild(choiceSelect(vis.actionKinds, action.kind, function (value) {
        action.kind = value;
        if (ACTION_SECONDS[value] !== undefined) {
          action.seconds = ACTION_SECONDS[value];
        } else {
          delete action.seconds;
        }
        renderSketchEditor();
        sketchChanged(0);
      }));
      if (ACTION_SECONDS[action.kind] !== undefined) {
        if (action.seconds === undefined) {
          action.seconds = ACTION_SECONDS[action.kind];
        }
        row.appendChild(labeled(action.kind === 'WAIT_UNTIL' ? 'until (s)' : 's', fractionInput(action.seconds,
          action.kind === 'WAIT_UNTIL' ? 0.5 : 0.1, 0, 30, function (value) {
            action.seconds = value;
            sketchChanged();
          })));
      }
      row.appendChild(smallButton('\u2715', 'Remove the action', function () {
        segment.actions.splice(index, 1);
        renderSketchEditor();
        sketchChanged(0);
      }));
      box.appendChild(row);
    });
    return box;
  }

  function pill(context, text, x, y, color) {
    context.save();
    context.font = '700 11px system-ui, Segoe UI, sans-serif';
    var width = context.measureText(text).width + 12;
    context.fillStyle = color;
    roundRect(context, x - width / 2, y - 9, width, 18, 9);
    context.fill();
    context.fillStyle = '#18181A';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, x, y + 0.5);
    context.restore();
  }

  function actionText(action) {
    var name = action.kind.replace(/_/g, ' ');
    if (action.kind === 'WAIT_UNTIL') {
      return 'WAIT UNTIL ' + action.seconds + ' s';
    }
    return name + (ACTION_SECONDS[action.kind] !== undefined && action.seconds ? ' ' + action.seconds + ' s' : '');
  }

  /** Markers as blue diamonds on the path, actions as labels at the segment ends. */
  function drawSteps(context, scale) {
    vis.sketch.segments.forEach(function (segment, index) {
      var points = segmentControlPoints(index);
      (segment.markers || []).forEach(function (marker) {
        var point = bezier(points, Math.max(0, Math.min(1, marker.t)));
        var screen = toScreen(visView, point[0], point[1]);
        var size = Math.max(5, 1.3 * scale);
        context.save();
        context.fillStyle = '#38bdf8';
        context.strokeStyle = '#18181A';
        context.lineWidth = 2;
        context.beginPath();
        context.moveTo(screen[0], screen[1] - size);
        context.lineTo(screen[0] + size, screen[1]);
        context.lineTo(screen[0], screen[1] + size);
        context.lineTo(screen[0] - size, screen[1]);
        context.closePath();
        context.fill();
        context.stroke();
        context.fillStyle = '#e0f2fe';
        context.font = '700 10.5px system-ui, Segoe UI, sans-serif';
        context.textBaseline = 'middle';
        context.lineWidth = 3;
        context.strokeStyle = 'rgba(24, 24, 26, 0.85)';
        var label = marker.name.replace(/_/g, ' ').toLowerCase();
        context.strokeText(label, screen[0] + size + 4, screen[1]);
        context.fillText(label, screen[0] + size + 4, screen[1]);
        context.restore();
      });
      if ((segment.actions || []).length) {
        var end = toScreen(visView, segment.end[0], segment.end[1]);
        var shoots = segment.actions.some(function (action) { return action.kind === 'SHOOT'; });
        pill(context, segment.actions.map(actionText).join(' + '), end[0], end[1] - Math.max(18, 5.5 * scale),
          shoots ? 'rgba(248, 113, 113, 0.95)' : 'rgba(74, 222, 128, 0.95)');
      }
    });
  }

  function routeSelected() {
    if (!vis.sketch) {
      toast('The Visualizer is still loading', true);
      return;
    }
    var index = vis.selected;
    var segment = vis.sketch.segments[index];
    if (!segment) {
      return;
    }
    var from = segmentStart(index);
    api('/api/visualizer/route', {
      fromX: from[0], fromY: from[1], toX: segment.end[0], toY: segment.end[1], deg: degrees(endHeading(index))
    }).then(function (reply) {
      var routed = reply.segments || [];
      if (!routed.length) {
        toast('No way around found', true);
        return;
      }
      if (routed.length === 1) {
        toast('A straight line from ' + (index === 0 ? 'the start' : 'point ' + index) + ' is already clear of the HIVE');
        return;
      }
      if (vis.sketch.segments.length - 1 + routed.length > 40) {
        toast('That would need more than 40 segments', true);
        return;
      }
      routed[0].markers = segment.markers || [];
      routed[routed.length - 1].actions = segment.actions || [];
      vis.sketch.segments.splice.apply(vis.sketch.segments, [index, 1].concat(routed));
      vis.selected = index + routed.length - 1;
      renderSketchEditor();
      sketchChanged(0);
      toast('Routed around the HIVE: ' + routed.length + ' segments');
    }).catch(function (error) { toast(error.message, true); });
  }

  function copyAuto() {
    if (!vis.result || !vis.result.autoJava) {
      toast(vis.result ? 'This dashboard cannot write autos' : 'Nothing to copy yet', true);
      return;
    }
    var file = vis.result.autoClass + '.java';
    showModal('Save as TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/drawn/' + file, vis.result.autoJava);
    copyText(vis.result.autoJava).then(function (ok) {
      if (ok) {
        toast('Auto OpMode copied: ' + file);
      }
    });
  }

  // ------------------------------------------------------------------ hardware (motors, gearboxes, servos)

  // ------------------------------------------------------------------ tests: test log and precision

  var tests = {data: null, precision: null, timer: null, opMode: '', open: {}};

  function loadTests() {
    clearTimeout(tests.timer);
    Promise.all([api('/api/tests'), api('/api/precision')]).then(function (replies) {
      tests.data = replies[0];
      tests.precision = replies[1];
      renderTests();
      renderPrecision();
    }).catch(function (error) {
      $('testsEmpty').textContent = 'Could not read the tests: ' + error.message;
      $('testsEmpty').classList.remove('hidden');
    }).then(function () {
      if (currentTab === 'tests') {
        tests.timer = setTimeout(loadTests, 2500);
      }
    });
  }

  function number(value, digits) {
    return typeof value === 'number' && isFinite(value) ? value.toFixed(digits) : '-';
  }

  function whenText(millis) {
    if (!millis) {
      return '-';
    }
    var date = new Date(millis);
    var pad = function (value) { return (value < 10 ? '0' : '') + value; };
    return pad(date.getDate()) + '/' + pad(date.getMonth() + 1) + ' ' + pad(date.getHours()) + ':' + pad(date.getMinutes());
  }

  function changeLines(changes) {
    var box = document.createElement('div');
    if (!changes || !changes.length) {
      box.className = 'muted';
      box.textContent = 'no change';
      return box;
    }
    changes.slice(0, 3).forEach(function (change) {
      var line = document.createElement('span');
      line.className = 'tests-change';
      line.textContent = change.id + ' ' + change.from + ' > ' + change.to;
      box.appendChild(line);
    });
    if (changes.length > 3) {
      var more = document.createElement('span');
      more.className = 'muted';
      more.textContent = '+' + (changes.length - 3) + ' more';
      box.appendChild(more);
    }
    box.title = changes.map(function (change) { return change.id + ': ' + change.from + ' > ' + change.to; }).join('\n');
    return box;
  }

  function pathsTable(paths) {
    var table = document.createElement('table');
    var head = table.insertRow();
    ['Path', 'Off (in)', 'Heading (deg)', 'Time (s)', 'End'].forEach(function (title) {
      var th = document.createElement('th');
      th.textContent = title;
      head.appendChild(th);
    });
    (paths || []).forEach(function (path) {
      var row = table.insertRow();
      [path.name, number(path.error, 2), number(path.heading, 1), number(path.seconds, 2),
        path.ending === 'SETTLED' ? 'settled' : path.ending === 'STUCK' ? 'blocked' : 'gave up'].forEach(function (text) {
        row.insertCell().textContent = text;
      });
    });
    return table;
  }

  function renderTests() {
    var data = tests.data;
    if (!data) {
      return;
    }
    var select = $('testsOpMode');
    var names = [];
    data.tests.forEach(function (test) {
      if (names.indexOf(test.opMode) < 0) {
        names.push(test.opMode);
      }
    });
    var wanted = ['ALL'].concat(names);
    if (select.options.length !== wanted.length || Array.prototype.some.call(select.options, function (option, index) { return option.value !== wanted[index]; })) {
      select.innerHTML = '';
      wanted.forEach(function (name) {
        var option = document.createElement('option');
        option.value = name;
        option.textContent = name === 'ALL' ? 'All OpModes' : name;
        select.appendChild(option);
      });
      select.value = names.indexOf(tests.opMode) >= 0 ? tests.opMode : 'ALL';
    }

    var running = $('testsRunning');
    if (data.running) {
      running.classList.remove('hidden');
      running.innerHTML = '';
      var title = document.createElement('b');
      title.textContent = 'Test ' + data.running.number + ' running';
      running.appendChild(title);
      running.appendChild(document.createTextNode(' (' + data.running.opMode + '): ' + (data.running.paths || []).length +
        ' paths ended so far. It is kept when the OpMode stops.'));
    } else {
      running.classList.add('hidden');
    }

    var shown = data.tests.filter(function (test) { return select.value === 'ALL' || test.opMode === select.value; });
    $('testsEmpty').classList.toggle('hidden', shown.length > 0);
    var table = $('testsTable');
    table.innerHTML = '';
    if (!shown.length) {
      return;
    }
    var head = document.createElement('thead');
    var headRow = head.insertRow();
    ['Test', 'When', 'OpMode', 'Changed since the test before', 'Paths', 'Avg off', 'Worst', 'Avg heading', 'Avg time', 'Note', ''].forEach(function (title) {
      var th = document.createElement('th');
      th.textContent = title;
      headRow.appendChild(th);
    });
    table.appendChild(head);
    var body = document.createElement('tbody');
    table.appendChild(body);
    shown.forEach(function (test) {
      var row = body.insertRow();
      row.className = test.best ? 'best' : '';
      row.insertCell().textContent = (test.best ? '\u2605 ' : '') + test.number;
      row.cells[0].title = test.best ? 'Best test of ' + test.opMode + ': smallest average end error' : '';
      row.insertCell().textContent = whenText(test.started);
      row.insertCell().textContent = test.opMode;
      row.insertCell().appendChild(changeLines(test.changes));
      row.insertCell().textContent = test.count + (test.notSettled ? ' (' + test.notSettled + ' not settled)' : '');
      row.insertCell().textContent = number(test.meanError, 2) + ' in';
      row.insertCell().textContent = number(test.worstError, 2) + ' in';
      row.insertCell().textContent = number(test.meanHeading, 1) + ' deg';
      row.insertCell().textContent = number(test.meanSeconds, 2) + ' s';
      row.insertCell().textContent = test.note || '';
      var actions = row.insertCell();
      actions.className = 'tests-actions';
      var details = document.createElement('button');
      details.className = 'ghost small';
      details.textContent = tests.open[test.number] ? 'Hide' : 'Paths';
      details.addEventListener('click', function () {
        tests.open[test.number] = !tests.open[test.number];
        renderTests();
      });
      var restore = document.createElement('button');
      restore.className = 'small';
      restore.textContent = 'Restore';
      restore.title = 'Put the Tuning values back as they were in test ' + test.number + ' (live; Save keeps them)';
      restore.addEventListener('click', function () {
        if (!window.confirm('Put every Tuning value back as it was in test ' + test.number + '?')) {
          return;
        }
        api('/api/tests/restore', {number: test.number}).then(function (reply) {
          toast('Test ' + test.number + ' restored: ' + reply.moved + ' values changed. Save keeps them.');
          loadState();
        }).catch(function (error) { toast(error.message, true); });
      });
      var note = document.createElement('button');
      note.className = 'ghost small';
      note.textContent = 'Note';
      note.addEventListener('click', function () {
        var text = window.prompt('Note for test ' + test.number + ' (new wheels, carpet...)', test.note || '');
        if (text === null) {
          return;
        }
        api('/api/tests/note', {number: test.number, text: text}).then(loadTests).catch(function (error) { toast(error.message, true); });
      });
      actions.appendChild(details);
      actions.appendChild(restore);
      actions.appendChild(note);
      if (tests.open[test.number]) {
        var extra = body.insertRow();
        extra.className = 'tests-details';
        var cell = extra.insertCell();
        cell.colSpan = 11;
        cell.appendChild(pathsTable(test.paths));
        if (test.changes && test.changes.length > 3) {
          var all = document.createElement('div');
          all.className = 'tests-change';
          all.textContent = test.changes.map(function (change) { return change.id + ' ' + change.from + ' > ' + change.to; }).join('   ');
          cell.appendChild(all);
        }
      }
    });
  }

  function renderPrecision() {
    var data = tests.precision;
    if (!data) {
      return;
    }
    $('precisionTolerance').textContent = 'on target: within ' + data.tolerance.position + ' in and ' + data.tolerance.heading + ' deg';
    var run = data.run;
    var runTable = $('precisionRun');
    runTable.innerHTML = '';
    var hasRun = run && run.rows && run.rows.length;
    $('precisionRunTitle').textContent = hasRun
      ? (run.live ? 'Now: ' : 'Last run: ') + run.opMode + (run.test > 0 ? ' (test ' + run.test + ')' : '')
      : '';
    if (hasRun) {
      fillPrecision(runTable, ['Point', 'Target x, y, heading', 'Off', 'Heading', 'Time', ''], run.rows.map(function (row) {
        return [row.name, number(row.x, 1) + ', ' + number(row.y, 1) + ', ' + number(row.h, 0) + '\u00b0',
          number(row.error, 2) + ' in', number(row.heading, 1) + '\u00b0', number(row.seconds, 2) + ' s',
          {text: row.ok ? 'on target' : 'off', className: row.ok ? 'cell-ok' : 'cell-bad'}];
      }));
    }
    var pointsTable = $('precisionPoints');
    pointsTable.innerHTML = '';
    var points = data.points || [];
    $('precisionEmpty').classList.toggle('hidden', points.length > 0 || hasRun);
    if (points.length) {
      fillPrecision(pointsTable, ['OpMode', 'Point', 'Runs', 'Avg', 'Worst', 'On target', 'Last runs'], points.map(function (point) {
        var inside = Math.round(100 * point.inside);
        return [point.opMode, point.name, String(point.runs), number(point.mean, 2) + ' in', number(point.worst, 2) + ' in',
          {text: inside + ' %', className: inside >= 90 ? 'cell-ok' : inside < 60 ? 'cell-bad' : ''},
          {spark: point.recent, tolerance: data.tolerance.position}];
      }));
    }
  }

  function fillPrecision(table, headings, rows) {
    var head = document.createElement('thead');
    var headRow = head.insertRow();
    headings.forEach(function (title) {
      var th = document.createElement('th');
      th.textContent = title;
      headRow.appendChild(th);
    });
    table.appendChild(head);
    var body = document.createElement('tbody');
    table.appendChild(body);
    rows.forEach(function (values) {
      var row = body.insertRow();
      values.forEach(function (value) {
        var cell = row.insertCell();
        if (value && value.spark) {
          var spark = document.createElement('span');
          spark.className = 'spark';
          var biggest = Math.max.apply(null, value.spark.concat([value.tolerance * 2]));
          value.spark.forEach(function (error) {
            var bar = document.createElement('i');
            bar.style.height = Math.max(2, Math.round(14 * error / biggest)) + 'px';
            bar.className = error > value.tolerance ? 'out' : '';
            bar.title = error.toFixed(2) + ' in';
            spark.appendChild(bar);
          });
          cell.appendChild(spark);
        } else if (value && typeof value === 'object') {
          cell.textContent = value.text;
          cell.className = value.className || '';
        } else {
          cell.textContent = value;
        }
      });
    });
  }

  function wireTests() {
    $('testsOpMode').addEventListener('change', function () {
      tests.opMode = $('testsOpMode').value;
      renderTests();
    });
    $('precisionClear').addEventListener('click', function () {
      if (!window.confirm('Clear the precision report (every point and its history)?')) {
        return;
      }
      api('/api/precision/clear', {}).then(loadTests).catch(function (error) { toast(error.message, true); });
    });
    // The judges summary opens as its own printable page.
    $('judgesSummary').addEventListener('click', function () {
      var opened = window.open('/summary', '_blank');
      if (!opened) {
        window.location.href = '/summary';
      }
    });
  }

  // ------------------------------------------------------------------ battery book (Hardware tab)

  function renderBatteries(data) {
    var select = $('batteryInRobot');
    if (document.activeElement !== select) {
      select.innerHTML = '';
      var none = document.createElement('option');
      none.value = '0';
      none.textContent = 'not chosen';
      select.appendChild(none);
      data.batteries.forEach(function (battery) {
        var option = document.createElement('option');
        option.value = String(battery.number);
        option.textContent = 'Battery ' + battery.number;
        select.appendChild(option);
      });
      select.value = String(data.inRobot || 0);
    }
    var live = $('batteryLive');
    if (data.running && data.running.battery > 0) {
      live.textContent = 'Running ' + data.running.opMode + ' on battery ' + data.running.battery + ': started at ' +
        (data.running.start == null ? '-' : data.running.start.toFixed(2)) + ' V, lowest so far ' +
        (data.running.min == null ? '-' : data.running.min.toFixed(2)) + ' V.';
    } else {
      live.textContent = data.inRobot ? '' : 'Choose the battery in the robot so its runs are kept.';
    }
    var table = $('batteryTable');
    table.innerHTML = '';
    var head = document.createElement('thead');
    var headRow = head.insertRow();
    ['#', 'Runs', 'Start', 'Lowest', 'Drop', 'End', 'Last used', 'Status', ''].forEach(function (title) {
      var th = document.createElement('th');
      th.textContent = title;
      headRow.appendChild(th);
    });
    table.appendChild(head);
    var body = document.createElement('tbody');
    table.appendChild(body);
    data.batteries.forEach(function (battery) {
      var row = body.insertRow();
      row.className = battery.inRobot ? 'battery-in' : '';
      var volts = function (value) { return typeof value === 'number' ? value.toFixed(2) + ' V' : '-'; };
      row.insertCell().textContent = (battery.inRobot ? '\u25b6 ' : '') + battery.number;
      row.insertCell().textContent = String(battery.runs);
      row.insertCell().textContent = volts(battery.start);
      row.insertCell().textContent = volts(battery.min);
      row.insertCell().textContent = typeof battery.drop === 'number' ? battery.drop.toFixed(2) + ' V' : '-';
      row.insertCell().textContent = volts(battery.end);
      row.insertCell().textContent = battery.lastUsed ? whenText(battery.lastUsed) : '-';
      var status = row.insertCell();
      status.className = 'battery-' + battery.status;
      status.textContent = battery.status === 'OK' ? 'ready' : battery.status === 'CHARGE' ? 'charge' :
        battery.status === 'WEAK' ? 'check' : 'new';
      status.title = battery.advice || '';
      var actions = row.insertCell();
      if (battery.runs > 0) {
        var forget = document.createElement('button');
        forget.className = 'ghost small';
        forget.textContent = 'Forget';
        forget.title = 'Delete the runs of battery ' + battery.number + ' (a new battery got this number)';
        forget.addEventListener('click', function () {
          if (window.confirm('Forget every run of battery ' + battery.number + '?')) {
            api('/api/batteries/forget', {number: battery.number}).then(renderBatteries).catch(function (error) { toast(error.message, true); });
          }
        });
        actions.appendChild(forget);
      }
      row.title = battery.advice || '';
    });
  }

  function wireBatteries() {
    $('batteryInRobot').addEventListener('change', function () {
      api('/api/batteries/select', {number: $('batteryInRobot').value}).then(function (data) {
        toast(Number($('batteryInRobot').value) > 0 ? 'Battery ' + $('batteryInRobot').value + ' is in the robot' : 'No battery chosen');
        renderBatteries(data);
      }).catch(function (error) { toast(error.message, true); });
    });
  }

  var hardware = {brand: 'ALL', data: null, timer: null};
  var BRAND_NAMES = {ALL: 'All', GOBILDA: 'goBILDA', REV: 'REV', AXON: 'Axon'};

  function loadHardware() {
    clearTimeout(hardware.timer);
    api('/api/batteries').then(renderBatteries).catch(function () { /* older robot: no battery book */ });
    api('/api/hardware').then(function (data) {
      hardware.data = data;
      renderHardware();
    }).catch(function (error) {
      $('hwParts').textContent = 'Could not read the hardware list: ' + error.message;
    }).then(function () {
      if (currentTab === 'hardware') {
        hardware.timer = setTimeout(loadHardware, 2500);   // Tuning changes show here too
      }
    });
  }

  function cell(row, text, className) {
    var element = document.createElement(row.parentNode && row.parentNode.tagName === 'THEAD' ? 'th' : 'td');
    element.textContent = text;
    if (className) {
      element.className = className;
    }
    row.appendChild(element);
    return element;
  }

  function fillTable(table, headings, rows) {
    table.innerHTML = '';
    var head = document.createElement('thead');
    var headRow = document.createElement('tr');
    head.appendChild(headRow);
    headings.forEach(function (heading) { cell(headRow, heading); });
    table.appendChild(head);
    var body = document.createElement('tbody');
    rows.forEach(function (values) {
      var row = document.createElement('tr');
      body.appendChild(row);
      values.forEach(function (value, index) { cell(row, value, index === 0 ? 'hw-brand' : index > 1 ? 'mono' : ''); });
    });
    table.appendChild(body);
  }

  function renderHardware() {
    var data = hardware.data;
    if (!data) {
      return;
    }
    var parts = $('hwParts');
    parts.innerHTML = '';
    if (!data.parts.length) {
      var empty = document.createElement('div');
      empty.className = 'empty';
      empty.textContent = 'No parts registered: BaygoDashboard.part("Turret", BaygoConfig.TURRET) in BaygoConfig.registerTuning().';
      parts.appendChild(empty);
    }
    data.parts.forEach(function (part) {
      var card = document.createElement('div');
      card.className = 'hw-part';
      var title = document.createElement('b');
      title.textContent = part.name;
      card.appendChild(title);
      Object.keys(part.info || {}).forEach(function (key) {
        var row = document.createElement('div');
        row.className = 'hw-row';
        var name = document.createElement('span');
        name.textContent = key;
        var value = document.createElement('span');
        value.className = key === 'motor' || key === 'servo' || key === 'motors' ? 'hw-model' : 'mono';
        value.textContent = String(part.info[key]);
        row.appendChild(name);
        row.appendChild(value);
        card.appendChild(row);
      });
      parts.appendChild(card);
    });
    var brands = $('hwBrands');
    if (!brands.children.length) {
      Object.keys(BRAND_NAMES).forEach(function (brand) {
        var button = document.createElement('button');
        button.textContent = BRAND_NAMES[brand];
        button.addEventListener('click', function () {
          hardware.brand = brand;
          renderHardware();
        });
        brands.appendChild(button);
      });
    }
    Array.prototype.forEach.call(brands.children, function (button, index) {
      button.classList.toggle('active', Object.keys(BRAND_NAMES)[index] === hardware.brand);
    });
    function wanted(item) {
      return hardware.brand === 'ALL' || item.brand === hardware.brand;
    }
    var motors = data.motors.filter(wanted);
    var servos = data.servos.filter(wanted);
    // A brand without motors (Axon) or servos shows only what it makes.
    $('hwMotors').classList.toggle('hidden', !motors.length);
    $('hwMotorsTitle').classList.toggle('hidden', !motors.length);
    $('hwServos').classList.toggle('hidden', !servos.length);
    $('hwServosTitle').classList.toggle('hidden', !servos.length);
    fillTable($('hwMotors'), ['Brand', 'Motor and gearbox', 'Ratio', 'Free speed', 'Ticks / turn', 'Stall torque', 'enum'],
      motors.map(function (motor) {
        return [BRAND_NAMES[motor.brand] || motor.brand, motor.label, motor.gearRatio + ' : 1', motor.freeRpm + ' rpm',
          String(motor.ticks), motor.stallTorqueNm + ' N m', motor.id];
      }));
    fillTable($('hwServos'), ['Brand', 'Servo', 'Travel', 'Pulses', 'Speed (6 V)', 'Torque (6 V)', 'enum'],
      servos.map(function (servo) {
        return [BRAND_NAMES[servo.brand] || servo.brand, servo.label, servo.rangeDegrees + ' deg',
          servo.pulseMinUs + '-' + servo.pulseMaxUs + ' us', servo.secondsPer60 + ' s / 60 deg', servo.torqueKgCm + ' kg cm', servo.id];
      }));
  }

  // ------------------------------------------------------------------ BAYMAX (the team's namesake from Big Hero 6)

  var BAYMAX_SAYS = {
    hello: 'Hello. I am BAYMAX, your personal robot healthcare companion.',
    ow: 'I was alerted to the need for medical attention when you said "Ow."',
    scanning: 'I will scan you now.',
    scanned: 'Scan complete.',
    satisfied: 'I am satisfied with my care.',
    fist: 'Fist bump. Ba-la-la-la-la.',
    noPatient: 'No patient yet: start an OpMode that drives with BaygoRobot (TeleOp, Auto or Practice) and I will look after it.',
    unreachable: 'I cannot reach the robot.',
    newAngle: 'Look for a new angle.',
    hairy: 'Hairy baby.'
  };
  var PAIN_WORDS = ['no pain', 'a little sore', 'a little sore', 'it hurts', 'it hurts', 'hurts a lot', 'hurts a lot',
    'badly hurt', 'badly hurt', 'worst pain', 'worst pain'];

  var baymax = {
    care: null, open: false, says: BAYMAX_SAYS.hello, fistBumps: null, lastOwId: null, owUntil: 0,
    chip: null, lockState: null, clicks: [], typed: '', audio: null, fistTimer: null,
    sound: localStorage.getItem('baygo.sound') !== 'off',
    face: localStorage.getItem('baygo.robotFace') !== 'off'
  };

  function painColor(pain) {
    return pain <= 2 ? '#22c55e' : pain <= 6 ? '#F2C230' : '#ef4444';
  }

  function painClass(pain) {
    return pain <= 2 ? 'ok' : pain <= 6 ? 'warn' : 'bad';
  }

  /** A face for the pain scale: a smile at 0, a frown and a tear at 10 (simple shapes drawn here). */
  function painFaceSvg(pain) {
    var curve = 31 + 6 - pain * 1.2;
    var brows = pain >= 6 ? '<path d="M10 12 L17 14.5 M29 14.5 L36 12" stroke="#18181A" stroke-width="2.2" stroke-linecap="round"/>' : '';
    var tear = pain >= 9 ? '<ellipse cx="13.5" cy="26" rx="2.2" ry="3.2" fill="#38bdf8"/>' : '';
    return '<svg viewBox="0 0 46 46" aria-hidden="true"><circle cx="23" cy="23" r="21" fill="' + painColor(pain) + '"/>' + brows +
      '<circle cx="15" cy="19.5" r="2.7" fill="#18181A"/><circle cx="31" cy="19.5" r="2.7" fill="#18181A"/>' + tear +
      '<path d="M13 31 Q23 ' + curve + ' 33 31" fill="none" stroke="#18181A" stroke-width="2.6" stroke-linecap="round"/></svg>';
  }

  function buildPainScale() {
    var scale = $('bmScale');
    scale.innerHTML = '';
    for (var level = 0; level <= 10; level++) {
      var cell = document.createElement('div');
      cell.className = 'bm-level';
      cell.style.color = painColor(level);
      cell.innerHTML = painFaceSvg(level) + '<b>' + level + '</b>';
      cell.title = level + ': ' + PAIN_WORDS[level];
      scale.appendChild(cell);
    }
  }

  function baymaxMood() {
    var care = baymax.care;
    return {
      sleeping: connection.state !== 'live',
      tired: !!(care && care.lowBattery),
      karate: !!(care && care.chip === 'KARATE'),
      worried: !!(care && care.pain >= 4),
      ow: Date.now() < baymax.owUntil
    };
  }

  function applyMood(element, mood) {
    element.classList.toggle('sleeping', mood.sleeping);
    element.classList.toggle('live', !mood.sleeping);
    element.classList.toggle('tired', mood.tired);
    element.classList.toggle('karate', mood.karate);
    element.classList.toggle('worried', mood.worried);
    element.classList.toggle('ow', mood.ow);
  }

  /** The face in the header: asleep offline, blinking when connected, wincing on an Ow, droopy on low battery, red armor with the KARATE chip. */
  function renderBaymaxButton() {
    var mood = baymaxMood();
    applyMood($('baymaxButton'), mood);
    applyMood($('bmBigFace'), mood);
    var care = baymax.care;
    var pain = $('baymaxPain');
    var chip = $('baymaxChip');
    if (care) {
      pain.textContent = care.pain;
      pain.className = 'baymax-pain ' + painClass(care.pain);
      chip.className = 'baymax-chip' + (care.chip === 'KARATE' ? ' karate' : '');
      chip.title = (care.chip === 'KARATE' ? 'KARATE chip: defense driving, the stance' : 'HEALTHCARE chip: normal driving')
        + (care.stance ? ' (stance holding)' : '');
      $('baymaxButton').title = 'BAYMAX: pain ' + care.pain + '/10, ' + care.label + (care.lowBattery ? ', low battery' : '');
    } else {
      pain.className = 'baymax-pain hidden';
      chip.className = 'baymax-chip hidden';
      $('baymaxButton').title = 'BAYMAX, your robot\'s healthcare companion (click, or type "ow")';
    }
  }

  function updateBaymax(packet) {
    var care = packet.care || null;
    if (!care && baymax.care) {
      baymax.lastOwId = 0;   // a new OpMode: every Ow from now on is news
    }
    baymax.care = care;
    if (care && care.ows && care.ows.length) {
      var newest = care.ows[care.ows.length - 1];
      if (baymax.lastOwId === null || newest.id < baymax.lastOwId) {
        baymax.lastOwId = newest.id;   // what happened before the page opened is no news
      } else if (newest.id > baymax.lastOwId) {
        baymax.lastOwId = newest.id;
        baymax.owUntil = Date.now() + 650;
        toast('Ow! ' + newest.part + ': ' + newest.what, true);
        playSound('ow');
        padRumble('ow');
        setTimeout(renderBaymaxButton, 700);
      }
    }
    var bumps = typeof packet.fistBumps === 'number' ? packet.fistBumps : 0;
    if (baymax.fistBumps !== null && bumps > baymax.fistBumps) {
      fistBump();
    }
    baymax.fistBumps = bumps;
    var values = packet.values || {};
    var chip = values['drive/chip'] || null;
    if (chip && baymax.chip && chip !== baymax.chip) {
      padRumble(chip === 'KARATE' ? 'karate' : 'healthcare');
      playSound(chip === 'KARATE' ? 'karate' : 'hello');
      toast(chip === 'KARATE' ? 'KARATE chip in: let go of the sticks and the robot plants itself' : 'HEALTHCARE chip in: normal driving');
    }
    baymax.chip = chip;
    var lock = values['lock/state'] || null;
    if (lock === 'LOCKED' && baymax.lockState && baymax.lockState !== 'LOCKED' && values['drive/stance'] !== true) {
      padRumble('lock');
    }
    baymax.lockState = lock;
    renderBaymaxButton();
    if (baymax.open) {
      renderBaymaxPanel();
    }
  }

  function bmEmpty(container, text) {
    var empty = document.createElement('div');
    empty.className = 'bm-empty';
    empty.textContent = text;
    container.appendChild(empty);
  }

  function bmItem(container, part, pain, what, extra, cared, isTreatment) {
    var box = document.createElement('div');
    box.className = 'bm-item' + (cared ? ' cared' : '');
    var row = document.createElement('div');
    row.className = 'bm-row';
    var name = document.createElement('b');
    name.className = 'bm-part';
    name.textContent = part;
    row.appendChild(name);
    var text = document.createElement('span');
    text.className = 'bm-what';
    text.textContent = what;
    row.appendChild(text);
    if (pain !== null) {
      var number = document.createElement('span');
      number.className = 'bm-painnum ' + painClass(pain);
      number.textContent = pain + '/10';
      row.appendChild(number);
    }
    box.appendChild(row);
    if (extra) {
      var line = document.createElement('div');
      line.className = isTreatment ? 'bm-cure' : 'bm-when';
      line.textContent = extra;
      box.appendChild(line);
    }
    container.appendChild(box);
  }

  function renderBaymaxPanel() {
    var care = baymax.care;
    $('bmSays').textContent = baymax.says;
    var pain = care ? care.pain : -1;
    Array.prototype.forEach.call($('bmScale').children, function (cell, level) {
      cell.classList.toggle('on', level === pain);
    });
    var status = $('bmStatus');
    status.innerHTML = '';
    function pill(text, kind) {
      var span = document.createElement('span');
      span.className = 'bm-pill ' + (kind || '');
      span.textContent = text;
      status.appendChild(span);
    }
    if (!care) {
      pill(connection.state === 'live' ? 'no patient' : 'not connected', '');
    } else {
      pill('Pain ' + care.pain + '/10: ' + care.label, painClass(care.pain));
      pill(care.chip === 'KARATE' ? 'KARATE chip' + (care.stance ? ', stance holding' : '') : 'HEALTHCARE chip',
        care.chip === 'KARATE' ? 'karate' : 'healthcare');
      if (typeof care.volts === 'number') {
        pill('Battery ' + care.volts.toFixed(2) + ' V' + (care.lowBattery ? ': low battery, top power '
          + Math.round(care.powerScale * 100) + '%' : ''), care.lowBattery ? 'bad' : 'ok');
      }
      pill(care.owCount + (care.owCount === 1 ? ' Ow' : ' Ows') + ', ' + care.scans + (care.scans === 1 ? ' scan' : ' scans'), '');
    }
    var findings = $('bmFindings');
    findings.innerHTML = '';
    if (!care) {
      bmEmpty(findings, BAYMAX_SAYS.noPatient);
    } else if (!care.findings.length) {
      bmEmpty(findings, 'Nothing hurts. Your robot is healthy.');
    } else {
      care.findings.forEach(function (finding) {
        bmItem(findings, finding.part, finding.pain, finding.diagnosis, finding.treatment, false, true);
      });
    }
    var ows = $('bmOws');
    ows.innerHTML = '';
    if (!care || !care.ows.length) {
      bmEmpty(ows, care ? 'No Ows yet.' : 'An Ow shows here the moment something hurts.');
    } else {
      care.ows.slice().reverse().forEach(function (ow) {
        bmItem(ows, ow.part, null, ow.what, (ow.ago < 1 ? 'just now' : Math.round(ow.ago) + ' s ago')
          + (ow.cared ? ', cared for' : ''), ow.cared, false);
      });
    }
  }

  function openBaymax(reason) {
    baymax.open = true;
    baymax.says = reason === 'ow' ? BAYMAX_SAYS.hello + ' ' + BAYMAX_SAYS.ow : BAYMAX_SAYS.hello;
    var panel = $('baymaxPanel');
    panel.querySelector('.bm-card').classList.remove('deflate');
    panel.classList.remove('hidden');
    renderBaymaxButton();
    renderBaymaxPanel();
    playSound('hello');
    if (reason === 'ow') {
      setTimeout(requestBaymaxScan, 1100);
    }
  }

  /** Closes the panel; deflate = the way BAYMAX goes back into his box. */
  function closeBaymax(deflate) {
    var panel = $('baymaxPanel');
    var card = panel.querySelector('.bm-card');
    if (!deflate) {
      panel.classList.add('hidden');
      baymax.open = false;
      return;
    }
    card.classList.add('deflate');
    setTimeout(function () {
      panel.classList.add('hidden');
      card.classList.remove('deflate');
      baymax.open = false;
    }, 560);
  }

  function restartAnimation(element, name) {
    element.classList.remove(name);
    void element.offsetWidth;
    element.classList.add(name);
  }

  function scanAnimation() {
    var big = $('bmBigFace');
    restartAnimation(big, 'scanning');
    setTimeout(function () { big.classList.remove('scanning'); }, 2600);
    var view = currentView();
    if (view && view.wrap) {
      restartAnimation(view.wrap, 'scanning');
      setTimeout(function () { view.wrap.classList.remove('scanning'); }, 1500);
    }
  }

  function requestBaymaxScan() {
    baymax.says = BAYMAX_SAYS.scanning;
    renderBaymaxPanel();
    scanAnimation();
    playSound('scan');
    api('/api/baymax/scan', {}).then(function (reply) {
      setTimeout(function () {
        var care = baymax.care;
        baymax.says = reply.patient && care
          ? BAYMAX_SAYS.scanned + ' Pain ' + care.pain + '/10: ' + care.label + '.'
          : BAYMAX_SAYS.noPatient;
        renderBaymaxPanel();
      }, 1300);
    }).catch(function () {
      baymax.says = BAYMAX_SAYS.unreachable;
      renderBaymaxPanel();
    });
  }

  function baymaxSatisfied() {
    baymax.says = BAYMAX_SAYS.satisfied;
    renderBaymaxPanel();
    api('/api/baymax/satisfied', {}).then(function (reply) {
      setTimeout(function () {
        var care = baymax.care;
        if (reply.patient && care && care.pain > 0 && care.findings.length) {
          var worst = care.findings[0];
          baymax.says = 'The Ows are cared for. Still hurting: ' + worst.part + ', ' + worst.diagnosis + '.';
          renderBaymaxPanel();
        } else {
          closeBaymax(true);
        }
      }, 700);
    }).catch(function () {
      closeBaymax(true);
    });
  }

  /** Fist bump. Ba-la-la-la-la. */
  function fistBump() {
    var old = $('fistBump');
    var overlay = old.cloneNode(true);
    old.parentNode.replaceChild(overlay, old);
    overlay.classList.remove('hidden', 'leaving');
    playSound('fist');
    padRumble('fist');
    clearTimeout(baymax.fistTimer);
    baymax.fistTimer = setTimeout(function () {
      overlay.classList.add('leaving');
      setTimeout(function () { overlay.classList.add('hidden'); }, 420);
    }, 2200);
  }

  function mochiWalk() {
    var old = $('mochi');
    var cat = old.cloneNode(true);
    old.parentNode.replaceChild(cat, old);
    cat.classList.remove('hidden');
    setTimeout(function () { cat.classList.add('hidden'); }, 7200);
  }

  /** Tadashi: "Look for a new angle." */
  function newAngle() {
    var view = currentView();
    if (view && view.wrap) {
      restartAnimation(view.wrap, 'new-angle');
      setTimeout(function () { view.wrap.classList.remove('new-angle'); }, 1300);
    }
    toast(BAYMAX_SAYS.newAngle + ' (Tadashi)');
  }

  /** Words typed anywhere (not in a text box, not while practising): "ow", "mochi", "tadashi", "bala". */
  function listenForWords(key) {
    baymax.typed = (baymax.typed + key.toLowerCase()).slice(-12);
    var typed = baymax.typed;
    if (/ow$/.test(typed)) {
      baymax.typed = '';
      openBaymax('ow');
    } else if (/(mochi|hairybaby)$/.test(typed)) {
      baymax.typed = '';
      mochiWalk();
    } else if (/tadashi$/.test(typed)) {
      baymax.typed = '';
      newAngle();
    } else if (/bala$/.test(typed)) {
      baymax.typed = '';
      fistBump();
    }
  }

  function audioContext() {
    var Context = window.AudioContext || window.webkitAudioContext;
    if (!Context) {
      return null;
    }
    if (!baymax.audio) {
      baymax.audio = new Context();
    }
    if (baymax.audio.state === 'suspended') {
      baymax.audio.resume().catch(function () {});
    }
    return baymax.audio;
  }

  function tone(context, start, frequency, duration, type, volume, slideTo) {
    var oscillator = context.createOscillator();
    var gain = context.createGain();
    oscillator.type = type;
    oscillator.frequency.setValueAtTime(frequency, start);
    if (slideTo) {
      oscillator.frequency.exponentialRampToValueAtTime(slideTo, start + duration);
    }
    gain.gain.setValueAtTime(0.0001, start);
    gain.gain.exponentialRampToValueAtTime(volume, start + 0.015);
    gain.gain.exponentialRampToValueAtTime(0.0001, start + duration);
    oscillator.connect(gain);
    gain.connect(context.destination);
    oscillator.start(start);
    oscillator.stop(start + duration + 0.03);
  }

  /** Small made-up sounds (no film audio): a thump and five falling notes for the fist bump. */
  function playSound(kind, retried) {
    if (!baymax.sound) {
      return;
    }
    var context = audioContext();
    if (!context) {
      return;
    }
    if (context.state !== 'running') {
      // Browsers start sound only after a click; try once more when it has started.
      if (!retried) {
        context.resume().then(function () {
          if (context.state === 'running') {
            playSound(kind, true);
          }
        }).catch(function () {});
      }
      return;
    }
    var now = context.currentTime + 0.02;
    if (kind === 'fist') {
      tone(context, now, 150, 0.14, 'sine', 0.22, 70);
      [740, 660, 590, 520, 470].forEach(function (frequency, i) {
        tone(context, now + 0.62 + i * 0.15, frequency, 0.1, 'triangle', 0.07);
      });
    } else if (kind === 'ow') {
      tone(context, now, 560, 0.2, 'sine', 0.06, 300);
    } else if (kind === 'scan') {
      tone(context, now, 280, 1.2, 'sine', 0.03, 900);
    } else if (kind === 'hello') {
      tone(context, now, 523, 0.16, 'sine', 0.06);
      tone(context, now + 0.18, 784, 0.24, 'sine', 0.06);
    } else if (kind === 'karate') {
      tone(context, now, 196, 0.08, 'square', 0.035);
      tone(context, now + 0.14, 262, 0.08, 'square', 0.035);
    }
  }

  /** Practice: the laptop gamepad feels what the robot's gamepads would (where the browser supports it). */
  function padRumble(kind) {
    if (currentTab !== 'practice' || !practice.running) {
      return;
    }
    var pad = connectedPad();
    var actuator = pad && pad.vibrationActuator;
    if (!actuator || typeof actuator.playEffect !== 'function') {
      return;
    }
    function pulse(delay, duration, strong, weak) {
      setTimeout(function () {
        var played = actuator.playEffect('dual-rumble', {duration: duration, strongMagnitude: strong, weakMagnitude: weak});
        if (played && played.catch) {
          played.catch(function () {});
        }
      }, delay);
    }
    if (kind === 'fist') {
      pulse(0, 140, 1, 1);
      [0.9, 0.75, 0.6, 0.45, 0.3].forEach(function (strength, i) {
        pulse(230 + i * 105, 70, i % 2 ? 0 : strength, i % 2 ? strength : 0);
      });
    } else if (kind === 'karate') {
      pulse(0, 90, 1, 1);
      pulse(160, 90, 1, 1);
    } else if (kind === 'healthcare') {
      pulse(0, 450, 0.35, 0.35);
    } else if (kind === 'lock') {
      pulse(0, 250, 0.8, 0.8);
    } else if (kind === 'ow') {
      pulse(0, 120, 0.6, 0.6);
    }
  }

  /** "Hello." BAYMAX inflates once per visit (skipped for reduced motion). */
  function helloSplash() {
    var reduced = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    if (reduced || sessionStorage.getItem('baygo.hello') || query.get('splash') === '0') {
      return;
    }
    sessionStorage.setItem('baygo.hello', '1');
    var splash = $('helloSplash');
    splash.classList.remove('hidden');
    function done() {
      splash.classList.add('leaving');
      setTimeout(function () { splash.classList.add('hidden'); }, 460);
    }
    splash.addEventListener('click', done);
    setTimeout(done, 1500);
  }

  function wireBaymax() {
    buildPainScale();
    $('bmSound').checked = baymax.sound;
    $('bmFaceOption').checked = baymax.face;
    $('baymaxButton').addEventListener('click', function () {
      var now = Date.now();
      baymax.clicks = baymax.clicks.filter(function (time) { return now - time < 1600; });
      baymax.clicks.push(now);
      audioContext();
      if (baymax.clicks.length >= 5) {
        baymax.clicks = [];
        fistBump();
        return;
      }
      if (baymax.open) {
        closeBaymax(false);
      } else {
        openBaymax('click');
      }
    });
    $('bmClose').addEventListener('click', function () { closeBaymax(false); });
    $('baymaxPanel').addEventListener('click', function (event) {
      if (event.target === $('baymaxPanel')) {
        closeBaymax(false);
      }
    });
    $('bmScan').addEventListener('click', requestBaymaxScan);
    $('bmSatisfied').addEventListener('click', baymaxSatisfied);
    $('bmSound').addEventListener('change', function () {
      baymax.sound = $('bmSound').checked;
      localStorage.setItem('baygo.sound', baymax.sound ? 'on' : 'off');
      if (baymax.sound) {
        audioContext();
        playSound('hello');
      }
    });
    $('bmFaceOption').addEventListener('change', function () {
      baymax.face = $('bmFaceOption').checked;
      localStorage.setItem('baygo.robotFace', baymax.face ? 'on' : 'off');
      scheduleDraw();
    });
    document.addEventListener('pointerdown', function () { audioContext(); }, {once: true});
    renderBaymaxButton();
  }

  // ------------------------------------------------------------------ drawing loop

  var drawQueued = false;
  function scheduleDraw() {
    if (drawQueued) {
      return;
    }
    drawQueued = true;
    requestAnimationFrame(function () {
      drawQueued = false;
      if (currentTab === 'live') {
        drawLiveField();
        if (!graph.paused) {
          drawGraph();
        }
      } else if (currentTab === 'planner') {
        drawPlanner();
        drawTimeline();
      } else if (currentTab === 'paths') {
        drawVisualizer();
        drawVisTimeline();
      } else if (currentTab === 'logs') {
        drawLogField();
        drawLogTimeline();
      } else if (currentTab === 'practice') {
        drawPracticeField();
        renderPracticeHud();
      }
    });
  }

  // ------------------------------------------------------------------ connection

  var source = null;
  function connect() {
    if (!('EventSource' in window)) {
      setInterval(function () {
        api('/api/telemetry').then(function (packet) { setConnection('live'); onPacket(packet); }, function () { setConnection('offline'); });
      }, 150);
      return;
    }
    source = new EventSource('/api/stream');
    source.addEventListener('open', function () {
      setConnection('live');
      loadState();
      loadHistory(graph.selected);
    });
    source.addEventListener('telemetry', function (event) {
      onPacket(JSON.parse(event.data));
    });
    source.addEventListener('tuning', function (event) {
      if (parseInt(event.data, 10) !== tuning.version) {
        loadState();
        planChanged();
      }
    });
    source.addEventListener('error', function () {
      setConnection(source.readyState === 2 ? 'offline' : 'reconnecting');
    });
  }

  // ------------------------------------------------------------------ buttons

  function showModal(title, body) {
    $('modalTitle').textContent = title;
    $('modalText').value = body;
    $('modal').classList.remove('hidden');
    $('modalText').focus();
    $('modalText').select();
  }

  function wireButtons() {
    $('tabLive').addEventListener('click', function () { showTab('live'); });
    $('tabPlanner').addEventListener('click', function () { showTab('planner'); });
    $('tabPaths').addEventListener('click', function () { showTab('paths'); });
    $('tabLogs').addEventListener('click', function () { showTab('logs'); });
    $('tabPractice').addEventListener('click', function () { showTab('practice'); });
    $('tabHardware').addEventListener('click', function () { showTab('hardware'); });
    $('tabTests').addEventListener('click', function () { showTab('tests'); });
    wireTests();
    wireBatteries();
    $('search').addEventListener('input', filterRows);
    $('saveButton').addEventListener('click', function () {
      api('/api/save', {}).then(function (reply) {
        toast('Saved ' + reply.saved + ' values on the ' + (isLaptop ? 'laptop' : 'robot'));
        loadState();
      }).catch(function (error) { toast(error.message, true); });
    });
    $('exportButton').addEventListener('click', function () {
      api('/api/export').then(function (code) {
        showModal('Paste into BaygoConfig (changed values only)', code);
        copyText(code).then(function (ok) {
          if (ok) {
            toast('Copied');
          }
        });
      });
    });
    $('resetButton').addEventListener('click', function () {
      if (confirm('Put every value back to the code value?')) {
        api('/api/reset', {}).then(applyState).then(planChanged);
      }
    });
    $('modalClose').addEventListener('click', function () { $('modal').classList.add('hidden'); });
    $('modal').addEventListener('click', function (event) {
      if (event.target === $('modal')) {
        $('modal').classList.add('hidden');
      }
    });
    $('modalCopy').addEventListener('click', function () {
      copyText($('modalText').value).then(function (ok) { toast(ok ? 'Copied' : 'Press Ctrl+C', !ok); });
    });
    $('pauseButton').addEventListener('click', function () {
      graph.paused = !graph.paused;
      $('pauseButton').textContent = graph.paused ? 'Resume' : 'Pause';
      scheduleDraw();
    });
    $('windowSelect').addEventListener('change', function () {
      graph.seconds = parseInt($('windowSelect').value, 10);
      scheduleDraw();
    });
    var canvas = $('fieldCanvas');
    canvas.addEventListener('mousemove', function (event) {
      var point = pointerField(liveView, event);
      $('cursor').textContent = 'x ' + point[0].toFixed(1) + '   y ' + point[1].toFixed(1);
    });
    canvas.addEventListener('mouseleave', function () { $('cursor').textContent = ''; });
    canvas.addEventListener('click', function (event) {
      var point = pointerField(liveView, event);
      var code = 'Pose.degrees(' + point[0].toFixed(1) + ', ' + point[1].toFixed(1) + ', 0)';
      copyText(code).then(function (ok) { toast((ok ? 'Copied: ' : '') + code); });
    });
    window.addEventListener('resize', function () {
      if (currentView()) {
        resizeView(currentView());
      }
      scheduleDraw();
    });
    document.addEventListener('keydown', function (event) {
      if (event.key === 'Escape') {
        $('modal').classList.add('hidden');
        if (baymax.open) {
          closeBaymax(false);
        }
      }
      if (currentTab === 'practice') {
        return;
      }
      var typing = ['INPUT', 'SELECT', 'TEXTAREA'].indexOf(document.activeElement.tagName) >= 0;
      if (!typing && !event.ctrlKey && !event.metaKey && !event.altKey && event.key && event.key.length === 1) {
        listenForWords(event.key);
      }
      if (event.key === ' ' && !typing && currentTab === 'planner') {
        event.preventDefault();
        setPlaying(!planner.playing);
      }
      if (event.key === ' ' && !typing && currentTab === 'logs') {
        event.preventDefault();
        setLogPlaying(!logs.playing);
      }
      if (event.key === ' ' && !typing && currentTab === 'paths') {
        event.preventDefault();
        setVisPlaying(!vis.playing);
      }
      if ((event.key === 'Delete' || event.key === 'Backspace') && !typing && currentTab === 'paths' && vis.sketch) {
        event.preventDefault();
        deleteSegment(vis.selected);
      }
    });
  }

  // ------------------------------------------------------------------ start

  setUpSource();
  renderPresets();
  renderLegend();
  wireButtons();
  wirePlanner();
  wireVisualizer();
  wireSync();
  wireLogs();
  wirePractice();
  wireBaymax();
  helloSplash();
  setConnection('connecting');
  setOpMode('', 'IDLE');
  updateValues({});
  var firstTab = query.get('tab') || localStorage.getItem('baygo.tab') || (isLaptop ? 'planner' : 'live');
  showTab(firstTab === 'practice' ? 'live' : firstTab);
  loadState();
  loadField();
  loadHistory(graph.selected);
  initPlanner();
  initVisualizer();
  initPractice();
  loadProfiles();
  connect();
  var startTime = parseFloat(query.get('t'));
  if (isFinite(startTime)) {
    planner.time = Math.max(0, startTime);
    vis.time = Math.max(0, startTime);
    setPlaying(false);
  } else {
    setPlaying(true);
  }
  setInterval(function () {
    if (source && source.readyState === 1 && connection.state !== 'live') {
      setConnection('live');
    }
  }, 1000);
})();
