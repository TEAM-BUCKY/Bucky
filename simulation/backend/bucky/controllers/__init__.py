from __future__ import annotations

from bucky.controllers.apf import APFController, APFParams
from bucky.controllers.behaviour_tree import BehaviourTreeController
from bucky.controllers.fsm import FSMController
from bucky.controllers.reactive import ReactiveController, ReactiveParams

SCRIPTED_CONTROLLERS = {
    "fsm": FSMController,
    "apf": APFController,
    "bt": BehaviourTreeController,
}

__all__ = ["APFController", "APFParams", "BehaviourTreeController", "FSMController",
           "ReactiveController", "ReactiveParams", "SCRIPTED_CONTROLLERS"]
