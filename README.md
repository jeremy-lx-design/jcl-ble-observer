# jcl-ble-observer

NimBLE host for observer / beacon devices, and a static device table.

Connectable advertising with payloads your app builds, continuous scanning with your parameters, TX power, and connection events for a GATT service such as jcl-devrpc. The scanner table aggregates advertisements per report window (count, mean / max RSSI, payload and scan response with change tracking) in static memory.

Part of the jcl libraries (category: ESP firmware). Used by [ble-tracking](https://github.com/jeremy-lx-design/ble-tracking).

## API

- `jcl_ble.h`
- `jcl_scanner.h`

## Dependencies

- [jcl-esp-base](https://github.com/jeremy-lx-design/jcl-esp-base)
- ESP-IDF bt (NimBLE)

jcl libraries don't include their dependencies as submodules: the project
using them adds every jcl library it needs, once, side by side.

## Use

```
git submodule add https://github.com/jeremy-lx-design/jcl-ble-observer libs/jcl-ble-observer
```

ESP-IDF: add the folder to `EXTRA_COMPONENT_DIRS` in your project's CMakeLists.txt and
`REQUIRES jcl-ble-observer` in your component.

Build-time sizes (`JCL_SCANNER_MAX_DEVICES`) have defaults in the headers. To change them, put
a `jcl_config.h` on your include path; every jcl header reads it first. ESP-IDF:
`idf_build_set_property(INCLUDE_DIRECTORIES <dir> APPEND)` before `project()`.

## License

MIT, see LICENSE.
