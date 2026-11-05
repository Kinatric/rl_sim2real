Vendored Ruckig Community 0.15.3 (MIT), from the official v0.15.3 archive.
See VENDORED.json for the archive URL and SHA256. Upstream files are unmodified.

The project uses library/cmake/Ruckig.cmake to build libruckig.a with cloud support,
examples, Python bindings and upstream tests disabled. No runtime download or
remote trajectory service is used. COLCON_IGNORE prevents discovery of this
vendored tree as a separate ROS package with upstream default options.

Only upstream include/, src/, cmake/, CMakeLists.txt, package.xml, LICENSE and
README.md are retained. The full upstream examples, tests and cloud dependencies
are intentionally excluded. Project coverage lives in ruckig_velocity_test.cpp.
