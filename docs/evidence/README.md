# External bench evidence archive

Large capture payloads can be stored outside the source checkout while reports,
analysis scripts, measurement tables, selected plots and calibration records
remain in Git. Each snapshot has a committed JSON catalog with original paths,
byte counts, SHA-256 checksums, Git blob IDs and the source commit.

## Initial archive

The archive created on 13 December 2026 is at
`/Users/janhabraken/Archives/cariboulite-evidence` on Jan's Mac. It contains the
98 tracked `.tar.gz`, `.jsonl.gz` and `.wav` files under `docs/baselines` from
commit `c7a9ac99f12f1b4720bcc65327c0fded6fcd2c5c`, totaling 1,506,135,636 bytes.
The catalog is [20261213-bulk-baselines.json](20261213-bulk-baselines.json).
The source payloads remain in the checkout and Git history. This establishes
the archive; it does not migrate or remove measurement evidence from Git.

The archive is outside Git but on the same Mac disk. An off-machine backup
has not been established. Copy the complete archive to a NAS or external disk
and verify it there before relying on it as an independent backup.

This first snapshot excludes ignored `build/` captures, private reproduction
files, EEPROM backups and firmware packages. In particular, keep the Mac raw IQ
copies recently removed from pi0b in place. They need a separate archive pass.

## Verify and restore

The tool requires Python 3.9 or newer and uses the standard library. Run from
the checkout root:

```sh
python3 tools/evidence_archive.py verify \
  --archive-root /Users/janhabraken/Archives/cariboulite-evidence \
  --manifest docs/evidence/20261213-bulk-baselines.json

python3 tools/evidence_archive.py restore \
  --archive-root /Users/janhabraken/Archives/cariboulite-evidence \
  --manifest docs/evidence/20261213-bulk-baselines.json \
  --destination /tmp/cariboulite-evidence-restored
```

Restore requires a new destination directory. It verifies all source objects
before restoring and checks each restored file. It recreates original relative
paths under that directory without unpacking capture archives. Existing
destinations are rejected. A failed restore may leave partial output, so use a
fresh destination on retry.

The complete archive contains `objects/sha256/`, `catalogs/`, this guide and a
standalone copy of `evidence_archive.py`. The standalone script supports verify
and restore without a Git checkout. Substitute its path and the catalog under
`catalogs/` in the commands above. Archive roots can move without changing the
catalog: object paths depend on checksums rather than machine-specific paths.

## Add a snapshot

Commit or preserve changes under `docs/baselines` first, then choose a new
catalog filename:

```sh
python3 tools/evidence_archive.py create \
  --archive-root /Users/janhabraken/Archives/cariboulite-evidence \
  --manifest docs/evidence/YYYYMMDD-bulk-baselines.json
```

Creation selects tracked baseline payloads with the suffixes listed above and
checks their bytes against the recorded Git blobs. It copies and hashes each
object before publishing the catalog. Identical payloads share one object;
existing objects are verified and existing catalogs cannot be overwritten.
Object publication uses hard links for atomic, non-overwriting publication;
creating snapshots requires a filesystem supporting hard links, such as APFS
or ext4. Verification and restoration do not require hard-link support.
The tool has no source-deletion command and does not change Git history.

Run the recovery and corruption checks with:

```sh
python3 tools/tests/test_evidence_archive.py
```
