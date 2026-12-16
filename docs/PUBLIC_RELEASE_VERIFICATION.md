# Public release verification

TCI `v1.0.0` is already public and remains available for before/after
reproduction. The corrected `v1.0.1` candidate therefore preserves the existing
repository history rather than creating a sanitized replacement history.

Run the tracked-tree release check from a clean candidate checkout:

```powershell
python tools/verify_public_release.py
```

The verifier scans every tracked text file for private host-path and credential
patterns, validates local Markdown links, and emits the exact commit, tree,
tracked-file count, checked-link count, and a path-plus-content inventory
SHA-256. CI runs this check before the platform builds.

Passing this check does not publish or tag the candidate. Release remains an
explicit owner-authorized operation after the platform CI jobs pass.
