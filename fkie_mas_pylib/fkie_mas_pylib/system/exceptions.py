# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************


from typing_extensions import override


class ListSelectionRequest(Exception):
    """ """

    def __init__(self, choices: list[str], error: str):
        Exception.__init__(self)
        self.choices = choices
        self.error = error

    @override
    def __repr__(self):
        return f"{self.__class__} <choices={self.choices}>::{self.error}"

    @override
    def __str__(self):
        return self.error


class BinarySelectionRequest(ListSelectionRequest):
    pass


class LaunchSelectionRequest(ListSelectionRequest):
    pass


class ParamSelectionRequest(ListSelectionRequest):
    pass


class StartException(Exception):
    pass


class AlreadyOpenException(Exception):
    def __init__(self, path: str, error: str):
        Exception.__init__(self)
        self.path = path
        self.error = error

    @override
    def __repr__(self):
        return f"{self.__class__} <path={self.path}>::{self.error}"

    @override
    def __str__(self):
        return self.error


class ResourceNotFound(AlreadyOpenException):
    pass


class RemoteException(Exception):
    def __init__(self, code: int | str, error: str):
        Exception.__init__(self)
        self.code = code
        self.error = error

    @override
    def __repr__(self):
        return f"{self.__class__} <code={self.code}>::{self.error}"

    @override
    def __str__(self):
        return self.error


class ConnectionException(Exception):
    def __init__(self, remote: str, error: str):
        Exception.__init__(self)
        self.remote = remote
        self.error = error

    @override
    def __repr__(self):
        return f"{self.__class__} <remote={self.remote}>::{self.error}"

    @override
    def __str__(self):
        return self.error
