"""Health observation must not compete with lifecycle manager startup."""
from concurrent.futures import Future
import importlib.util
from pathlib import Path
from types import MethodType, SimpleNamespace


spec=importlib.util.spec_from_file_location('ready_observation',
    Path(__file__).resolve().parents[1]/'scripts/navigation_ready.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Client:
    def __init__(self):
        self.calls=[];self.removed=[]

    def service_is_ready(self):
        return True

    def call_async(self,request):
        future=Future();self.calls.append((request,future));return future

    def remove_pending_request(self,future):
        self.removed.append(future)


def observer():
    names=['planner_server','controller_server','bt_navigator']
    node=SimpleNamespace(names=names,lifecycle_clients={n:Client() for n in names},
        pending={},states={},queried={n:0. for n in names},poll_index=0,
        active_client=Client(),active_future=None,active_queried=0.,active_answered=0.,
        manager_active=False,manager=Client(),state='WAITING_INPUTS',start_future=None)
    node.poll=MethodType(module.NavigationReady.poll,node)
    node.begin_startup=MethodType(module.NavigationReady.begin_startup,node)
    return node


def count_queries(node):
    return sum(len(c.calls) for c in node.lifecycle_clients.values())


def test_startup_cancels_observers_and_does_not_query_until_manager_returns():
    node=observer();node.poll(10.)
    old_state=next(iter(node.pending.values()));old_active=node.active_future
    node.states={n:1 for n in node.names}
    node.begin_startup(10.1)
    assert old_state.cancelled() and old_active.cancelled()
    assert not node.pending and not node.states
    assert len(node.manager.calls)==1
    assert node.manager.calls[0][0].command==node.manager.calls[0][0].STARTUP
    queries=count_queries(node);active_queries=len(node.active_client.calls)
    # Simulate a slow BT configure callback, longer than the old polling period.
    for now in (11.,12.,15.,20.):
        node.poll(now)
    assert count_queries(node)==queries
    assert len(node.active_client.calls)==active_queries
    node.start_future.set_result(SimpleNamespace(success=True))
    node.poll(21.)
    assert count_queries(node)==queries+1
    assert len(node.active_client.calls)==active_queries+1
    assert node.states=={}  # preflight states cannot certify readiness


def test_health_queries_are_serial_and_cover_every_server():
    node=observer();node.poll(10.)
    assert count_queries(node)==1
    node.poll(10.25)
    assert count_queries(node)==1  # no burst while the first reply is outstanding
    for index,name in enumerate(node.names):
        assert list(node.pending)==[name]
        node.pending[name].set_result(SimpleNamespace(current_state=SimpleNamespace(id=3)))
        node.poll(10.5+index*.25)
    assert node.states=={n:3 for n in node.names}


def test_rejected_startup_never_triggers_an_automatic_transition_retry():
    node=observer();node.begin_startup(10.)
    node.start_future.set_result(SimpleNamespace(success=False))
    node.poll(12.);node.poll(20.)
    assert len(node.manager.calls)==1
    assert count_queries(node)==0
    assert not node.active_client.calls


def test_completed_preflight_does_not_send_an_extra_server_query_before_startup():
    node=observer();node.poll(10.)
    for index,name in enumerate(node.names):
        assert list(node.pending)==[name]
        node.pending[name].set_result(SimpleNamespace(current_state=SimpleNamespace(id=1)))
        node.poll(10.5+index*.25)
    assert count_queries(node)==len(node.names)
    assert not node.pending
    node.begin_startup(12.)
    assert len(node.manager.calls)==1
