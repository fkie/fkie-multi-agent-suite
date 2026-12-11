# MAS GUI

Node Manager for ROS (1/2).

The MAS GUI is composed by two main parts: A Back-End component (daemon with WebSocket), and a Front-End Component (powered by [Electron](https://www.electronjs.org/) and [ReactJS](https://reactjs.org/)). Data exchange between the daemon and the Front-End takes place via the [WebSocket](../doc/websocket.md). The description of the message formats can be found [here](../doc/interface.md).

## Install

We need to first install dependencies and run both Front and Back-End components:

### Install dependencies

You need a running [TTYD](https://github.com/tsl0922/ttyd) to show screen or log output of the nodes.

```bash
sudo snap install ttyd --classic
```

#### Update nodejs to v22

The code have been tested with `NodeJS v22.21.0`:

```bash
curl -fsSL https://deb.nodesource.com/setup_22.x | sudo -E bash -
sudo apt-get install -y nodejs
```

### Server Side (Back-End)

```bash
cd ros_workspace/src
git clone https://github.com/fkie/fkie-multi-agent-suite.git fkie-multi-agent-suite
rosdep update
rosdep install -i --as-root pip:false --reinstall --from-paths fkie-multi-agent-suite
```

Then build all packages:

```bash
catkin build fkie_mas_meta
```

or

```bash
colcon build --packages-up-to fkie_mas_meta
```

### Client Side (Front-End)

Only for developer mode: Download and install JavaScript module dependencies:

```bash
cd fkie_mas_gui
npm install
npm run build
```

## Usage

Run the app in developer mode:

```bash
npm run dev:ns
```

The app will start automatically the local daemon and master discovery nodes.

## Start only as node (without GUI)

Starts a server on default port 6274. You can change the port in **electron.vite.config.ts**.

```bash
npm run server:ns
```

Then open in browser <http://localhost:6274>

## Environment variables

| Variable                                             | Description                                                                                                                                |
| ---------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------ |
| `ROS_VERSION`                                        | Default for `--ros-version`.                                                                                                               |
| `ROS_DOMAIN_ID`                                      | Default for `--ros-domain-id`.                                                                                                             |
| `MAS_CONFIG_DIR`                                     | Default for `--config-dir`: directory of the settings files.                                                                               |
| `MAS_API_TOKEN`                                      | Default for `--headless-server-token`. Preferred over the command line argument, because arguments are visible in the process list (`ps`). |
| `START_MINIMIZED`                                    | If set, the GUI window starts minimized.                                                                                                   |
| `ELECTRON_GET_USE_PROXY`, `GLOBAL_AGENT_HTTPS_PROXY` | Proxy for downloading the electron packages, see [Known Issues](#known-issues).                                                            |
| `NODE_OPTIONS=--use-env-proxy`                       | Proxy for npm, e.g. for updating the licenses.                                                                                             |

Set internally, do not set them manually: `MAS_DETACHED` (marks the detached GUI process), `ELECTRON_RENDERER_URL` (set by the development server).

## Configuration files

Settings and the application state (layout, provider configurations, themes, ...) are stored in two JSON files:

| File                | Content                                               |
| ------------------- | ----------------------------------------------------- |
| `mas-settings.json` | Values of the settings that differ from the defaults. |
| `mas-state.json`    | Application state, grouped by namespace.              |

Location, in this order:

1. `--config-dir <path>`
2. `MAS_CONFIG_DIR`
3. the user data directory of the app, e.g. `~/.config/fkie-mas-gui` (headless mode: the subdirectory `headless`)

The same files are used by the Electron GUI and by browsers connected to the headless server, so settings and themes are shared. To pre-configure a system, copy the files into the configuration directory **while the app is not running**. Changes of the files while the app is running are not detected and will be overwritten.

Example of a hand-written `mas-settings.json` (`namespace`, `version` and `updatedAt` are optional):

```json
{
  "records": {
    "activeTheme": { "value": "my-theme" },
    "fontSize": { "value": 16 }
  }
}
```

Safety of the files:

- Files are written atomically (temporary file and rename). A backup `*.bak` is created at most once per minute.
- A file with an unknown format or invalid JSON is **never overwritten**. It is renamed to `*.invalid-<timestamp>`, the backup or an empty configuration is used instead.
- Settings can still be exported and imported with the buttons in the settings panel.
- Early versions stored the data in the IndexedDB of the browser. The Electron GUI copies this data once into the files. Existing keys in the files take precedence. Browsers connected to a headless server do not migrate automatically, use export/import instead.

## Headless mode

Starts a web server instead of the GUI. The default port is 6275.

```bash
mas-gui --headless
mas-gui --headless --headless-server-port 8080 --headless-server-host 127.0.0.1
```

Then open <http://localhost:6275> in a browser.

For development:

```bash
npm run server:ns
```

### Security of the headless server

By default **no token is required**. Everyone who can reach the server can read and change the settings. Choose one of the following:

- Listen only on the local machine: `--headless-server-host 127.0.0.1`. The server then only accepts requests with a loopback host name (protection against DNS rebinding).
- Set an access token:

```bash
MAS_API_TOKEN=my-long-secret-token mas-gui.appimage --headless
```

With a token, the browser asks for it once and remembers it. Alternatively open `http://host:6275/?token=my-long-secret-token`; the token is removed from the address bar afterwards. A token should have at least 8 characters.

Write requests from other origins are always rejected (CSRF protection). The token is not part of the response of `/api/cliArgs`. The token only protects the storage API. For access over untrusted networks use a reverse proxy with TLS, which must pass the `Host` header unchanged.

In the development server (Vite) the path `/api/storage` must be proxied to the backend, like `/api/cliArgs`.

## Additional Tools

- To package the client component into an AppImage, run:

```bash
cd fkie_mas_gui
npm run build:linux
```

- update licenses of dependencies

```bash
export NODE_OPTIONS=--use-env-proxy
npm install -g license-report
license-report --config=./license-report-config.json > src/renderer/deps-licenses.json
```

## Known Issues

- mas-gui: error while loading shared libraries: libasound.so.2: cannot open shared object file: No such file or directory

```bash
sudo apt install libasound2t64
```

- If you work behind a proxy, you might need to explicitly specify the `URL` and `PORT` before downloading the electron packages. The problem occurs when installing the package (`npm install`).

```bash
export ELECTRON_GET_USE_PROXY=true
export GLOBAL_AGENT_HTTPS_PROXY=http://XXX.XXX.XXX.XXX:XXXX
```

- `The SUID sandbox helper binary was found, but is not configured correctly. Rather than run without sandboxing I'm aborting now.`: You can check [https://github.com/electron/electron/issues/42510](https://github.com/electron/electron/issues/42510) for more details. Use `--no-sandbox` argument as workaround, e.g.:

```bash
npm run dev -- --no-sandbox
```

or

```bash
mas-gui.appimage --no-sandbox
```

- If you get the SFPT error: `getSftpChannel: Packet length XXXXXX exceeds max length of XXXXX`, it might be caused by an `echo` command on the `.bashrc` file. Make sure all `echo` commands are defined only for interactive shells. For instance in `.bashrc`:

```bash
...
# If not running interactively, don't do anything
case $- in
    *i*) ;;
      *) return;;
esac

echo "your echo commands here!"
```

See related reports on [Stack Exchange](https://unix.stackexchange.com/questions/61580/sftp-gives-an-error-received-message-too-long-and-what-is-the-reason), [SSH2 GitHub](https://github.com/mscdex/ssh2/issues/509) or [StackOverflow](https://stackoverflow.com/questions/33409233/getting-received-too-large-sftp-packet-when-logging-in-with-root-using-winscp).

- _You don't see the correct output in external terminal_. Try to change your default terminal:

```bash
sudo update-alternatives --config x-terminal-emulator
```

## Maintainers

- Francisco Garcia
- [Carlos Tampier](carlos.tampier.cotoras@fkie.fraunhofer.de)
- [Alexander Tiderko](alexander.tiderko@fkie.fraunhofer.de)

## License

MIT © [Fraunhofer FKIE](https://www.fkie.fraunhofer.de/en.html)
