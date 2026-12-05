from __future__ import annotations

import os
import secrets
from dataclasses import dataclass, field

try:
    from dotenv import load_dotenv

    load_dotenv()
except Exception:  # noqa: BLE001
    pass


def _origins(raw: str) -> list[str]:
    raw = (raw or "").strip()
    if not raw or raw == "*":
        return ["*"]
    return [o.strip() for o in raw.split(",") if o.strip()]


@dataclass
class Settings:
    username: str = os.getenv("APP_USERNAME", "admin")
    password: str = os.getenv("APP_PASSWORD", "")
    ingest_token: str = os.getenv("INGEST_TOKEN") or secrets.token_urlsafe(24)
    port: int = int(os.getenv("PORT", "8000"))
    cors_origins: list[str] = field(
        default_factory=lambda: _origins(os.getenv("CORS_ORIGINS", "*"))
    )
    enable_local_worker: bool = os.getenv("ENABLE_LOCAL_WORKER", "1") not in ("0", "false", "False")
    local_slots: int = max(1, int(os.getenv("LOCAL_SLOTS", "1") or "1"))
    eval_slots: int = max(1, int(os.getenv("EVAL_SLOTS", "1") or "1"))

    github_client_id: str = os.getenv("GITHUB_CLIENT_ID", "")
    github_client_secret: str = os.getenv("GITHUB_CLIENT_SECRET", "")
    github_org: str = os.getenv("GITHUB_ORG", "")
    public_url: str = os.getenv("PUBLIC_URL", "").rstrip("/")
    session_ttl_days: float = float(os.getenv("SESSION_TTL_DAYS", "14") or "14")
    db_path: str = os.getenv("DB_PATH", "state/bucky.db")

    @property
    def oauth_enabled(self) -> bool:
        return bool(self.github_client_id and self.github_client_secret and self.github_org)

    @property
    def control_enabled(self) -> bool:
        """Whether control endpoints accept *any* auth method."""
        return self.oauth_enabled or bool(self.password)


settings = Settings()
