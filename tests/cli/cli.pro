# Headless tests of flow5-cli: the command logic is compiled in, not the program

TEMPLATE = app
TARGET = tst_cli

QT = core testlib

include(../common/common.pri)
include(../../flow5-cli/src/cli.pri)

SOURCES += tst_cli.cpp planediff.cpp
HEADERS += planediff.h
