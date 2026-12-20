# Huayan Linux SDK

Tested with HY7 C++ samples V1.0.18.0, Linux x86-64. Obtain the vendor archive
through an authorized channel. The vendor files are local inputs excluded from Git.
From the driver package, with SDK set to the extracted folder, run

```bash
install -Dm644 "${SDK:?set SDK to the extracted directory}/samples/HR_Pro.h" external/hy7_cpp_examples/samples/HR_Pro.h
install -Dm644 "$SDK/lib/libHR_Pro.so" external/hy7_cpp_examples/lib/libHR_Pro.so
(cd external/hy7_cpp_examples && sha256sum -c ../SHA256SUMS)
```

The checksums identify the version tested here. Review an unexpected mismatch
before building. Keep headers and libraries from one release. Do not extract
the sample project into the workspace, where colcon could discover it.

Alternatively pass `--cmake-args -DHUAYAN_SDK_ROOT="$SDK"` to colcon. Use
`--cmake-clean-cache` when changing an existing build back to the package default.
The plugin installs the library beside itself and looks there via `$ORIGIN`.
Use a normal install for deployment. Development symlink installs can still
reference the source tree. Check redistribution terms before sharing binaries
or the install tree.
