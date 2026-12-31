# Vendored copy for termviz

This is `xml-rpc 0.1.0` from crates.io with one change: `src/client.rs` uses `ureq` instead of
`hyper 0.10`, which has known vulnerabilities. Remove this copy when `rosrust` uses a fixed version.

# XML-RPC

A pure Rust implementation of [xml-rpc](http://xmlrpc.scripting.com/spec.html).
