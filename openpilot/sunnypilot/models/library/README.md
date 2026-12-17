# Offline model bundles

Add one directory per bundle with a manifest.json containing a source (chestnut
or qcom) and a bundles array in the same format as the model catalog. For each
artifact, use its local basename as file_name and bundled://<file_name> as the
download URI, with the SHA256 of the actual artifact. Include any source files
and checksum files alongside it. The selector ignores missing or invalid PKLs.

Run git lfs pull after checkout to materialize the LFS files. Chestnut big
models require the Chestnut runner; they cannot run on the C4 alone.

For bundles without a local PKL, an optional HTTPS fallback_url in
download_uri lets the model manager download and verify the artifact. To use
the bundle offline immediately, place the matching PKL beside manifest.json
before starting the device.

PKL files in this library are tracked with Git LFS. When adding a bundle,
ensure the LFS server accepts writes and the new objects are available to
devices that pull the branch.
