/* The record button: red while the camera records, with how long it has
 * recorded, whoever started it (this page, MAVLink or automatic recording).
 * It follows the camera app's recording state, and starts and stops
 * recording without leaving the page. */
(() => {
  const script = document.currentScript;
  const forms = [...document.querySelectorAll('form[data-record]')];
  const badges = [...document.querySelectorAll('[data-record-badge]')];
  if (!script || (!forms.length && !badges.length)) return;
  // The camera app's last answer that said whether it records, or how a start
  // or stop from this page went; null until there is one, and the button is
  // then as the page was served. known is false while its latest answer says
  // nothing, as while it saves a photo: the button keeps the last state, so a
  // click still stops a recording. knownAt is when one last said (at first,
  // when the page was served), askedAt when the status request out was sent.
  // 10 s with no answer that says, or with that request unanswered (one to a
  // camera that has lost power can wait far longer), the page no longer shows
  // a recording time and says it does not know, the button still as it was.
  // Until the first answer (answered), the page shows the state it was served
  // with, for those 10 s at most. elapsed is the recording time at since.
  const STALE_MS = 10000;
  let state = null, known = false, answered = false, knownAt = performance.now(), askedAt = 0;
  let elapsed = 0, since = 0;
  let busy = false, polling = false, failure = '', failureUntil = 0;
  // Starts and stops begun and ended: a status answer asked for before the
  // last of these shows the state before it, so it is dropped and asked again.
  let actions = 0;
  const clock = ms => {
    const seconds = Math.max(0, Math.floor(ms / 1000));
    const minutes = String(Math.floor(seconds / 60) % 60).padStart(2, '0') + ':' + String(seconds % 60).padStart(2, '0');
    return seconds >= 3600 ? Math.floor(seconds / 3600) + ':' + minutes : minutes;
  };
  const render = () => {
    const recording = !!(state && state.recording);
    const now = performance.now();
    const stale = (!known && now - knownAt >= STALE_MS) || (polling && now - askedAt >= STALE_MS);
    const shown = recording && !stale;
    const served = !answered && !stale;
    const time = L.rec + ' ' + clock(elapsed + (recording ? now - since : 0));
    const failed = failure !== '' && now < failureUntil;
    for (const form of forms) {
      const button = form.querySelector('.record-toggle');
      const text = form.querySelector('.record-state');
      if (button) {
        if (state) {
          button.textContent = recording ? L.stop : L.start;
          button.classList.toggle('danger', recording);
          button.setAttribute('aria-pressed', recording ? 'true' : 'false');
          button.setAttribute('formaction', recording ? '/sensors/record/stop' : '/sensors/record/start');
        }
        button.disabled = busy || !!(state && state.saving);
      }
      if (text && (!served || failed)) {
        text.classList.toggle('recording', shown && !failed);
        text.classList.toggle('failed', failed);
        text.textContent = failed ? failure : shown ? time : stale ? L.unknown :
          state && state.saving ? L.saving : known ? '' : L.unknown;
      }
    }
    if (!served) for (const badge of badges) {
      badge.hidden = !shown;
      if (shown) badge.textContent = time;
    }
  };
  const refresh = async () => {
    if (polling) return;
    polling = true;
    askedAt = performance.now();
    const asked = actions;
    try {
      const response = await fetch('/record/status.json', {cache: 'no-store'});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      const data = await response.json();
      if (asked !== actions) return;
      answered = true;
      if (data.recording === null) known = false;
      else {
        state = {recording: data.recording === true, saving: data.saving === true};
        known = true;
        knownAt = performance.now();
        elapsed = Number(data.elapsed_ms) || 0;
        since = performance.now();
      }
    } catch (_) {
      if (asked === actions) known = false;
    } finally {
      polling = false;
      render();
      if (asked !== actions) refresh();
    }
  };
  for (const form of forms) {
    form.addEventListener('submit', async event => {
      event.preventDefault();
      if (busy) return;
      // What the button showed when clicked: the last state known here, or
      // as the page was served until the camera app first says.
      const button = event.submitter || form.querySelector('.record-toggle');
      const action = button ? button.getAttribute('formaction') || '' : '';
      const stop = action ? /\/stop$/.test(action) : !!(state && state.recording);
      busy = true;
      actions++;
      failure = '';
      render();
      try {
        const response = await fetch(stop ? '/record/stop' : '/record/start', {
          method: 'POST', headers: {'Content-Type': 'application/x-www-form-urlencoded'},
          body: new URLSearchParams({csrf: script.dataset.csrf})});
        const message = (await response.text()).trim();
        if (!response.ok) throw new Error(message || ('HTTP ' + response.status));
        state = {recording: !stop, saving: false};
        known = answered = true;
        knownAt = performance.now();
        elapsed = 0;
        since = performance.now();
      } catch (error) {
        failure = L.failed + (error && error.message ? error.message : L.unknownError);
        failureUntil = performance.now() + 8000;
      } finally {
        busy = false;
        actions++;
        render();
        refresh();
      }
    });
  }
  refresh();
  window.setInterval(() => { if (!document.hidden) refresh(); }, 1000);
  // Between answers the timer runs on this page's clock, and a request out is
  // watched for its 10 s, recording or not.
  window.setInterval(() => { if ((state && state.recording) || polling) render(); }, 250);
  document.addEventListener('visibilitychange', () => { if (!document.hidden) refresh(); });
})();
/* The Live page's photo button: takes the photo and says how it went,
 * without leaving the page (leaving it hands the gimbal back). */
(() => {
  const script = document.currentScript;
  const forms = [...document.querySelectorAll('form[data-photo]')];
  if (!script || !forms.length) return;
  for (const form of forms) {
    const button = form.querySelector('button');
    const text = form.querySelector('.photo-state');
    let clear = 0;
    const show = (message, failed) => {
      if (!text) return;
      text.textContent = message;
      text.classList.toggle('failed', failed);
    };
    form.addEventListener('submit', async event => {
      event.preventDefault();
      if (!button || button.disabled) return;
      button.disabled = true;
      window.clearTimeout(clear);
      show(L.photoTaking, false);
      try {
        const response = await fetch('/photo/capture', {
          method: 'POST', headers: {'Content-Type': 'application/x-www-form-urlencoded'},
          body: new URLSearchParams({csrf: script.dataset.csrf})});
        const message = (await response.text()).trim();
        if (!response.ok) throw new Error(message || ('HTTP ' + response.status));
        show(L.photoSaved, false);
      } catch (error) {
        show(L.photoFailed + (error && error.message ? error.message : L.unknownError), true);
      } finally {
        button.disabled = false;
        clear = window.setTimeout(() => show('', false), 6000);
      }
    });
  }
})();
