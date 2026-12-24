/* The record button (webroot/record.js) with a small DOM stub: clicked before
 * the camera app's first status answer, it does what the button showed as
 * the page was served, Stop while recording and Start otherwise; a status
 * answer asked for before a start, arriving after it, is dropped and asked
 * again; and while the camera app's answers say nothing, as while it saves a
 * photo, or the status request fails, the button keeps the last state it
 * had, so a click during a recording stops it; and 10 s on, as when the camera
 * is gone, or 10 s after a status request that gets no answer was sent, the
 * page hides the REC badge and says it does not know, the button still Stop,
 * until an answer comes again. A request unanswered is watched also before the
 * first answer, the page meanwhile as served, and while not recording. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');

async function click(source, served) {
    const attributes = {formaction: '/sensors/record/' + served};
    const button = {textContent: '', disabled: false, classList: {toggle() {}},
                    getAttribute: name => attributes[name], setAttribute: (name, value) => { attributes[name] = value; }};
    let submit = null;
    const form = {querySelector: query => query === '.record-toggle' ? button : null,
                  addEventListener: (kind, handler) => { if (kind === 'submit') submit = handler; }};
    const sent = [];
    const context = {
        L: {rec: 'REC', stop: 'Stop recording', start: 'Start recording', saving: 'Saving', unknown: '?',
            failed: 'Failed: ', unknownError: 'unknown'},
        document: {currentScript: {dataset: {csrf: '00'}}, hidden: false, addEventListener() {},
                   querySelectorAll: query => query === 'form[data-record]' ? [form] : []},
        window: {setInterval() {}, setTimeout() {}, clearTimeout() {}},
        performance: {now: () => 0},
        URLSearchParams,
        // The status answer never comes: the click is before it.
        fetch: url => {
            if (url === '/record/status.json') return new Promise(() => {});
            sent.push(url);
            return Promise.resolve({ok: true, text: async () => 'done'});
        },
    };
    vm.runInNewContext(source, context);
    await submit({preventDefault() {}, submitter: button});
    return sent;
}

async function stale(source) {
    const attributes = {formaction: '/sensors/record/start'};
    const button = {textContent: '', disabled: false, classList: {toggle() {}},
                    getAttribute: name => attributes[name], setAttribute: (name, value) => { attributes[name] = value; }};
    let submit = null;
    const form = {querySelector: query => query === '.record-toggle' ? button : null,
                  addEventListener: (kind, handler) => { if (kind === 'submit') submit = handler; }};
    // Each status request, answered when the test says.
    const statuses = [];
    const context = {
        L: {rec: 'REC', stop: 'Stop recording', start: 'Start recording', saving: 'Saving', unknown: '?',
            failed: 'Failed: ', unknownError: 'unknown'},
        document: {currentScript: {dataset: {csrf: '00'}}, hidden: false, addEventListener() {},
                   querySelectorAll: query => query === 'form[data-record]' ? [form] : []},
        window: {setInterval() {}, setTimeout() {}, clearTimeout() {}},
        performance: {now: () => 0},
        URLSearchParams,
        fetch: url => url === '/record/status.json' ? new Promise(resolve => statuses.push(resolve))
                                                    : Promise.resolve({ok: true, text: async () => 'Recording started'}),
    };
    const settle = async () => { for (let i = 0; i < 10; i++) await new Promise(resolve => setImmediate(resolve)); };
    const answer = recording => ({ok: true, json: async () => ({recording, saving: false, elapsed_ms: 0})});
    vm.runInNewContext(source, context);
    assert.equal(statuses.length, 1);
    await submit({preventDefault() {}, submitter: button});
    assert.equal(button.textContent, 'Stop recording');
    // The answer asked for before the start says it is not recording.
    statuses[0](answer(false));
    await settle();
    assert.equal(button.textContent, 'Stop recording');
    assert.equal(statuses.length, 2);
    statuses[1](answer(true));
    await settle();
    assert.equal(button.textContent, 'Stop recording');
}

// The status answers come from the test: {recording: null} is the web
// server's answer when the camera app does not answer in time, and a status
// request can also fail.
async function unknown(source, served, answers) {
    const attributes = {formaction: '/sensors/record/' + served};
    const button = {textContent: '', disabled: false, classList: {toggle() {}},
                    getAttribute: name => attributes[name], setAttribute: (name, value) => { attributes[name] = value; }};
    const text = {textContent: '', classList: {toggle() {}}};
    let submit = null, poll = null;
    const form = {querySelector: query => query === '.record-toggle' ? button : query === '.record-state' ? text : null,
                  addEventListener: (kind, handler) => { if (kind === 'submit') submit = handler; }};
    const sent = [];
    const context = {
        L: {rec: 'REC', stop: 'Stop recording', start: 'Start recording', saving: 'Saving', unknown: '?',
            failed: 'Failed: ', unknownError: 'unknown'},
        document: {currentScript: {dataset: {csrf: '00'}}, hidden: false, addEventListener() {},
                   querySelectorAll: query => query === 'form[data-record]' ? [form] : []},
        window: {setInterval: (callback, ms) => { if (ms === 1000) poll = callback; },
                 setTimeout() {}, clearTimeout() {}},
        performance: {now: () => 0},
        URLSearchParams,
        fetch: url => {
            if (url !== '/record/status.json') {
                sent.push(url);
                return Promise.resolve({ok: true, text: async () => 'done'});
            }
            const answer = answers.shift();
            if (answer === 'fail') return Promise.reject(new Error('network'));
            return Promise.resolve({ok: true, json: async () => ({recording: answer, saving: false, elapsed_ms: 0})});
        },
    };
    const settle = async () => { for (let i = 0; i < 10; i++) await new Promise(resolve => setImmediate(resolve)); };
    vm.runInNewContext(source, context);
    await settle();
    const seen = [[button.textContent, attributes.formaction, text.textContent]];
    while (answers.length) {
        poll();
        await settle();
        seen.push([button.textContent, attributes.formaction, text.textContent]);
    }
    await submit({preventDefault() {}, submitter: button});
    return {seen, sent};
}

// The camera gone for good while it records: answers that say nothing and
// failed requests, the page's clock in now. Until 10 s after the last answer
// that said, the badge counts on; then it goes, and the state text says the
// state is unavailable, while the button stays Stop. An answer brings it back.
// Then a status request that gets no answer, as one to a camera that has lost
// power, which holds the next ones back: the same, 10 s after it was sent.
async function lost(source) {
    let now = 0;
    const attributes = {formaction: '/sensors/record/start'};
    const button = {textContent: '', disabled: false, classList: {toggle() {}},
                    getAttribute: name => attributes[name], setAttribute: (name, value) => { attributes[name] = value; }};
    const text = {textContent: '', classList: {toggle() {}}};
    const badge = {hidden: true, textContent: ''};
    let submit = null, poll = null, tick = null;
    const form = {querySelector: query => query === '.record-toggle' ? button : query === '.record-state' ? text : null,
                  addEventListener: (kind, handler) => { if (kind === 'submit') submit = handler; }};
    const sent = [], answers = [true], hung = [];
    let asked = 0;
    const context = {
        L: {rec: 'REC', stop: 'Stop recording', start: 'Start recording', saving: 'Saving',
            unknown: 'Recording state unavailable', failed: 'Failed: ', unknownError: 'unknown'},
        document: {currentScript: {dataset: {csrf: '00'}}, hidden: false, addEventListener() {},
                   querySelectorAll: query => query === 'form[data-record]' ? [form] :
                                              query === '[data-record-badge]' ? [badge] : []},
        window: {setInterval: (callback, ms) => { if (ms === 1000) poll = callback; if (ms === 250) tick = callback; },
                 setTimeout() {}, clearTimeout() {}},
        performance: {now: () => now},
        URLSearchParams,
        fetch: url => {
            if (url !== '/record/status.json') {
                sent.push(url);
                return Promise.resolve({ok: true, text: async () => 'done'});
            }
            asked++;
            const answer = answers.shift();
            if (answer === 'fail') return Promise.reject(new Error('network'));
            if (answer === 'hang') return new Promise(resolve => hung.push(resolve));
            return Promise.resolve({ok: true, json: async () => ({recording: answer, saving: false, elapsed_ms: 0})});
        },
    };
    const settle = async () => { for (let i = 0; i < 10; i++) await new Promise(resolve => setImmediate(resolve)); };
    const ask = async (at, answer) => { now = at; answers.push(answer); poll(); await settle(); };
    vm.runInNewContext(source, context);
    await settle();
    assert.deepEqual([button.textContent, badge.hidden, badge.textContent, text.textContent],
                     ['Stop recording', false, 'REC 00:00', 'REC 00:00']);
    for (let second = 1; second <= 9; second++) await ask(second * 1000, second % 2 ? null : 'fail');
    assert.deepEqual([button.textContent, badge.hidden, badge.textContent, text.textContent],
                     ['Stop recording', false, 'REC 00:09', 'REC 00:09']);
    await ask(10000, null);
    assert.deepEqual([button.textContent, attributes.formaction, badge.hidden, text.textContent],
                     ['Stop recording', '/sensors/record/stop', true, 'Recording state unavailable']);
    await ask(12000, true);
    assert.deepEqual([button.textContent, badge.hidden, badge.textContent, text.textContent],
                     ['Stop recording', false, 'REC 00:00', 'REC 00:00']);
    await ask(23000, 'fail');
    assert.deepEqual([badge.hidden, text.textContent], [true, 'Recording state unavailable']);
    await ask(24000, true);
    assert.deepEqual([badge.hidden, badge.textContent], [false, 'REC 00:00']);
    await ask(25000, 'hang');
    now = 34900; tick(); poll(); await settle();
    assert.deepEqual([button.textContent, badge.hidden, badge.textContent, text.textContent],
                     ['Stop recording', false, 'REC 00:10', 'REC 00:10']);
    now = 35000; tick(); poll(); await settle();
    assert.deepEqual([button.textContent, attributes.formaction, badge.hidden, text.textContent],
                     ['Stop recording', '/sensors/record/stop', true, 'Recording state unavailable']);
    assert.equal(asked, 15);
    hung.shift()({ok: true, json: async () => ({recording: true, saving: false, elapsed_ms: 11000})});
    await settle();
    assert.deepEqual([button.textContent, badge.hidden, badge.textContent, text.textContent],
                     ['Stop recording', false, 'REC 00:11', 'REC 00:11']);
    await submit({preventDefault() {}, submitter: button});
    assert.deepEqual(sent, ['/record/stop']);
}

// A status request that gets no answer: the first one, the page served while
// recording, whose text and button stay as served until 10 s have passed;
// and one while not recording. Each time the page then says the state is
// unavailable, the button as it was, until the answer comes.
async function unanswered(source, served) {
    let now = 0;
    const recording = served === 'stop';
    const attributes = {formaction: '/sensors/record/' + served};
    const button = {textContent: recording ? 'Stop recording' : 'Start recording', disabled: false,
                    classList: {toggle() {}},
                    getAttribute: name => attributes[name], setAttribute: (name, value) => { attributes[name] = value; }};
    const text = {textContent: recording ? 'REC 01:02' : '', classList: {toggle() {}}};
    const badge = {hidden: true, textContent: 'REC'};
    let poll = null, tick = null;
    const form = {querySelector: query => query === '.record-toggle' ? button : query === '.record-state' ? text : null,
                  addEventListener() {}};
    const answers = recording ? ['hang'] : [false], hung = [];
    const context = {
        L: {rec: 'REC', stop: 'Stop recording', start: 'Start recording', saving: 'Saving',
            unknown: 'Recording state unavailable', failed: 'Failed: ', unknownError: 'unknown'},
        document: {currentScript: {dataset: {csrf: '00'}}, hidden: false, addEventListener() {},
                   querySelectorAll: query => query === 'form[data-record]' ? [form] :
                                              query === '[data-record-badge]' ? [badge] : []},
        window: {setInterval: (callback, ms) => { if (ms === 1000) poll = callback; if (ms === 250) tick = callback; },
                 setTimeout() {}, clearTimeout() {}},
        performance: {now: () => now},
        URLSearchParams,
        fetch: () => {
            const answer = answers.shift();
            if (answer === 'hang') return new Promise(resolve => hung.push(resolve));
            return Promise.resolve({ok: true, json: async () => ({recording: answer, saving: false, elapsed_ms: 0})});
        },
    };
    const settle = async () => { for (let i = 0; i < 10; i++) await new Promise(resolve => setImmediate(resolve)); };
    const seen = () => [button.textContent, attributes.formaction, badge.hidden, text.textContent];
    vm.runInNewContext(source, context);
    await settle();
    // Sent at 0 while recording; at 1 s, after an answer, while not.
    const sent = recording ? 0 : 1000;
    if (!recording) {
        assert.deepEqual(seen(), ['Start recording', '/sensors/record/start', true, '']);
        now = sent; answers.push('hang'); poll(); await settle();
    }
    now = sent + 9900; tick(); poll(); await settle();
    assert.deepEqual(seen(), recording ? ['Stop recording', '/sensors/record/stop', true, 'REC 01:02']
                                       : ['Start recording', '/sensors/record/start', true, '']);
    now = sent + 10000; tick(); poll(); await settle();
    assert.deepEqual(seen(), [button.textContent, '/sensors/record/' + served, true, 'Recording state unavailable']);
    assert.equal(button.textContent, recording ? 'Stop recording' : 'Start recording');
    hung.shift()({ok: true, json: async () => ({recording, saving: false, elapsed_ms: recording ? 70000 : 0})});
    await settle();
    assert.deepEqual(seen(), recording ? ['Stop recording', '/sensors/record/stop', false, 'REC 01:10']
                                       : ['Start recording', '/sensors/record/start', true, '']);
    if (recording) assert.equal(badge.textContent, 'REC 01:10');
}

(async () => {
    const source = fs.readFileSync(process.argv[2], 'utf8');
    assert.deepEqual(await click(source, 'stop'), ['/record/stop']);
    assert.deepEqual(await click(source, 'start'), ['/record/start']);
    await stale(source);
    // Served while recording, and the first answer says nothing: the button
    // stays as served.
    let result = await unknown(source, 'stop', [null]);
    assert.deepEqual(result.seen, [['', '/sensors/record/stop', '?']]);
    assert.deepEqual(result.sent, ['/record/stop']);
    // Recording, then answers that say nothing and a failed request: Stop
    // stays, with the recording's time, and a click stops the recording.
    result = await unknown(source, 'start', [true, null, 'fail']);
    for (const [shown, action, time] of result.seen) {
        assert.equal(shown, 'Stop recording');
        assert.equal(action, '/sensors/record/stop');
        assert.equal(time, 'REC 00:00');
    }
    assert.deepEqual(result.sent, ['/record/stop']);
    // Not recording, then an answer that says nothing: Start stays, and the
    // page says it does not know.
    result = await unknown(source, 'stop', [false, null]);
    assert.deepEqual(result.seen, [['Start recording', '/sensors/record/start', ''],
                                   ['Start recording', '/sensors/record/start', '?']]);
    assert.deepEqual(result.sent, ['/record/start']);
    await lost(source);
    await unanswered(source, 'stop');
    await unanswered(source, 'start');
    console.log('PASS record button: before the first status answer it stops or starts as the page showed; '
                + 'a status answer asked for before a start is dropped and asked again; while the camera app '
                + 'says nothing or the request fails, it keeps the last state, so a click stops a recording, '
                + 'and 10 s on, or 10 s after a request that gets no answer, it hides the REC badge and says the '
                + 'state is unavailable, also for the first request, the page meanwhile as served, and while '
                + 'not recording');
})().catch(error => { console.error(error); process.exit(1); });
