/* The record button: red while the camera records, with how long it has
 * recorded, whoever started it (this page, MAVLink or automatic recording).
 * It follows the camera app's recording state, and starts and stops
 * recording without leaving the page. */
(() => {
  const script = document.currentScript;
  const forms = [...document.querySelectorAll('form[data-record]')];
  const badges = [...document.querySelectorAll('[data-record-badge]')];
  if (!script || (!forms.length && !badges.length)) return;
  // The camera app's answer, or null while it gives none; elapsed is its
  // recording time when the answer came, at since.
  let state = null, elapsed = 0, since = 0;
  let busy = false, polling = false, failure = '', failureUntil = 0;
  const clock = ms => {
    const seconds = Math.max(0, Math.floor(ms / 1000));
    const minutes = String(Math.floor(seconds / 60) % 60).padStart(2, '0') + ':' + String(seconds % 60).padStart(2, '0');
    return seconds >= 3600 ? Math.floor(seconds / 3600) + ':' + minutes : minutes;
  };
  const render = () => {
    const recording = !!(state && state.recording);
    const time = L.rec + ' ' + clock(elapsed + (recording ? performance.now() - since : 0));
    const failed = failure !== '' && performance.now() < failureUntil;
    for (const form of forms) {
      const button = form.querySelector('.record-toggle');
      const text = form.querySelector('.record-state');
      if (button) {
        button.textContent = recording ? L.stop : L.start;
        button.classList.toggle('danger', recording);
        button.setAttribute('aria-pressed', recording ? 'true' : 'false');
        button.setAttribute('formaction', recording ? '/sensors/record/stop' : '/sensors/record/start');
        button.disabled = busy || !!(state && state.saving);
      }
      if (text) {
        text.classList.toggle('recording', recording && !failed);
        text.classList.toggle('failed', failed);
        text.textContent = failed ? failure : recording ? time : state && state.saving ? L.saving : state ? '' : L.unknown;
      }
    }
    for (const badge of badges) {
      badge.hidden = !recording;
      if (recording) badge.textContent = time;
    }
  };
  const refresh = async () => {
    if (polling) return;
    polling = true;
    try {
      const response = await fetch('/record/status.json', {cache: 'no-store'});
      if (!response.ok) throw new Error('HTTP ' + response.status);
      const data = await response.json();
      if (data.recording === null) state = null;
      else {
        state = {recording: data.recording === true, saving: data.saving === true};
        elapsed = Number(data.elapsed_ms) || 0;
        since = performance.now();
      }
    } catch (_) {
      state = null;
    } finally {
      polling = false;
      render();
    }
  };
  for (const form of forms) {
    form.addEventListener('submit', async event => {
      event.preventDefault();
      if (busy) return;
      const stop = !!(state && state.recording);
      busy = true;
      failure = '';
      render();
      try {
        const response = await fetch(stop ? '/record/stop' : '/record/start', {
          method: 'POST', headers: {'Content-Type': 'application/x-www-form-urlencoded'},
          body: new URLSearchParams({csrf: script.dataset.csrf})});
        const message = (await response.text()).trim();
        if (!response.ok) throw new Error(message || ('HTTP ' + response.status));
        state = {recording: !stop, saving: false};
        elapsed = 0;
        since = performance.now();
      } catch (error) {
        failure = L.failed + (error && error.message ? error.message : L.unknownError);
        failureUntil = performance.now() + 8000;
      } finally {
        busy = false;
        render();
        refresh();
      }
    });
  }
  refresh();
  window.setInterval(() => { if (!document.hidden) refresh(); }, 1000);
  // Between answers the timer runs on this page's clock.
  window.setInterval(() => { if (state && state.recording) render(); }, 250);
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
