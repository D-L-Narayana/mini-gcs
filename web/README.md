# web

The static site served at https://mini-gcs.vercel.app:

* `index.html`, `base.css`, `style.css`, `assets/`: the project page.
* `demo/index.html`: the loader page for the WebAssembly build (download progress, a WebGL check,
  and a readable message when the application cannot start).
* `vercel.json`: trailing slashes and a cache lifetime for the demo files.

The application itself is not committed. To publish, take `mini-gcs.js`, `mini-gcs.wasm` and
`qtloader.js` from a WebAssembly build (`build-wasm/`, or the `mini-gcs-wasm` artifact of a CI
run), put them in `demo/`, and serve the folder with any static host:

```bash
cp build-wasm/mini-gcs.js build-wasm/mini-gcs.wasm build-wasm/qtloader.js web/demo/
python3 -m http.server --directory web 8000      # http://localhost:8000
```

The server has to send `application/wasm` for the `.wasm` file, and compression is worth having
(about 24 MB becomes about 9 MB). No cross-origin isolation headers are needed, because the build
is single-threaded.
