from __future__ import annotations

import secrets
from typing import Optional

from fastapi import Depends, HTTPException, Request, status
from fastapi.security import HTTPBasic, HTTPBasicCredentials

from .config import settings
from .users import UserStore

SESSION_COOKIE = "bucky_session"
OAUTH_STATE_COOKIE = "bucky_oauth_state"

_security = HTTPBasic(auto_error=False)


def _user_store(request: Request) -> UserStore:
    store = getattr(request.app.state, "user_store", None)
    if store is None:  # pragma: no cover — wiring guarantees this in app startup
        raise HTTPException(status_code=500, detail="User store not initialised.")
    return store


def current_user(request: Request) -> Optional[dict]:
    """Resolve the session cookie to a user dict, or ``None`` (never raises)."""
    if not settings.oauth_enabled:
        return None
    token = request.cookies.get(SESSION_COOKIE, "")
    return _user_store(request).user_for_session(token)


def require_control(
    request: Request,
    credentials: Optional[HTTPBasicCredentials] = Depends(_security),
) -> str:
    """Authorise a control action; return the acting identity or raise 401/503."""
    if not settings.control_enabled:
        raise HTTPException(
            status_code=status.HTTP_503_SERVICE_UNAVAILABLE,
            detail=(
                "Control is disabled: configure GitHub OAuth "
                "(GITHUB_CLIENT_ID/SECRET/ORG) or set APP_PASSWORD."
            ),
        )

    if settings.oauth_enabled:
        user = current_user(request)
        if user is None:
            raise HTTPException(
                status_code=status.HTTP_401_UNAUTHORIZED,
                detail="Sign in with GitHub to control training.",
            )
        return user["login"]

    if credentials is None:
        raise HTTPException(
            status_code=status.HTTP_401_UNAUTHORIZED,
            detail="Authentication required",
        )
    user_ok = secrets.compare_digest(credentials.username, settings.username)
    pass_ok = secrets.compare_digest(credentials.password, settings.password)
    if not (user_ok and pass_ok):
        raise HTTPException(
            status_code=status.HTTP_401_UNAUTHORIZED,
            detail="Invalid credentials",
        )
    return credentials.username
