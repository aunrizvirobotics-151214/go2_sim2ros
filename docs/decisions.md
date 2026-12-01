# Decisions

## 2026-12-01: Git over HTTPS with a fine-grained token
- **Context:** the container has no SSH client; no sudo to install one.
- **Decision:** HTTPS + fine-grained PAT scoped to this repo only, 90-day expiry, stored in /workspace (volume).
- **Trade-off:** token is plaintext on a shared PC → limited scope and expiry.
