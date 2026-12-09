# flow5-cli: headless command line tool on flow5-lib and flow5-io-lib (QtCore only).
# Not part of flow5.pro: built with packaging/linux/cli.sh (./docker/dev.sh cli), after the main build.
# The libraries are taken from build/<config>/, as in tests/common/common.pri.

TEMPLATE = app
TARGET = flow5-cli

QT = core
CONFIG += c++20 console
CONFIG -= app_bundle

DEFINES += OPENBLAS

# the libraries of the main build, in build/<config>/
FL5BUILD = $$clean_path($$OUT_PWD/..)

INCLUDEPATH += $$PWD/../XFoil-lib
INCLUDEPATH += $$PWD/../flow5-lib
INCLUDEPATH += $$PWD/../flow5-lib/api
INCLUDEPATH += $$PWD/../flow5-io-lib
INCLUDEPATH += $$PWD/../flow5-io-lib/api

LIBS += -L$$FL5BUILD/XFoil-lib -lXFoil
LIBS += -L$$FL5BUILD/flow5-lib -lflow5-lib
LIBS += -L$$FL5BUILD/flow5-io-lib -lflow5-io-lib
# the build image links libopenblasp.so in /usr/local/lib (see docker/Dockerfile), not a default linker path
LIBS += -L/usr/local/lib -lopenblasp

# flow5-lib headers include OpenCascade headers
INCLUDEPATH += /usr/local/include/opencascade /usr/include/opencascade

include(src/cli.pri)

SOURCES += src/main.cpp
