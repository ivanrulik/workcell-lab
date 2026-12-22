# 0004 — Reproduce managed Gazebo viewing and frame checks

Decision IDs: none

Document the guest packages and SSH forwarding used to view the managed Gazebo scene. Add runnable checks for both deployed ObjectWorld transforms.

On the preserved Ubuntu guest, the documented package list passed an apt dry run and the documented SSH command opened the managed Gazebo GUI. The descriptor compiled with Core's Bazel-built protoc. Both read-only RPCs passed, and deliberately requesting a missing object or an incorrect offset produced a nonzero exit with a diagnostic.

The guest was parked after verification. A fresh guest install and build were not repeated.
