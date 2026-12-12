# RCS WebXR Extension

WebXR teleoperation app for RCS. The operator opens a URL in the Meta Quest browser, enters AR and
teleoperates; no APK and no separate alignment script are needed. The browser app ships inside the
Python package.

This extension depends on [`rcs-core`](https://pypi.org/project/rcs-core/).

This extension is under construction.

## Installation

Install from PyPI:

```shell
pip install rcs-webxr
```

Warning: plain `pip install rcs-webxr` will install the published `rcs-core` dependency from PyPI.

If you want this extension to use your local RCS checkout instead of the published `rcs-core` package, first install the main package from the repository root:

```shell
pip install -ve . --no-build-isolation
pip install -ve extensions/rcs_webxr
```

A source install builds the browser app with `npm ci && npm run build` in `web/` and therefore needs
Node.js 20 or newer with npm; without it the build stops with an error. Wheels from PyPI contain the
built app and need no Node. To reuse a bundle that is already built in `src/rcs_webxr/web_dist`, set
`RCS_WEBXR_SKIP_WEB_BUILD=1`.

## Browser app development

```shell
cd extensions/rcs_webxr/web
npm ci
npm run dev        # vite dev server
npm run build      # writes the bundle to ../src/rcs_webxr/web_dist
npm run lint
npm run typecheck
npm test           # vitest unit tests
npx playwright install chromium
npm run test:e2e   # playwright end-to-end tests, headless chromium
```

## Tests

```shell
pytest extensions/rcs_webxr/tests
```
