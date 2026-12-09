# Command logic of flow5-cli, without main(): shared by the program and the tests (tests/cli)

INCLUDEPATH += $$PWD

HEADERS += $$PWD/cli.h \
           $$PWD/cli_common.h \
           $$PWD/stripcsv.h

SOURCES += $$PWD/cli.cpp \
           $$PWD/cli_common.cpp \
           $$PWD/cmd_foil.cpp \
           $$PWD/cmd_info.cpp \
           $$PWD/cmd_modes.cpp \
           $$PWD/cmd_plane.cpp \
           $$PWD/cmd_polar.cpp \
           $$PWD/cmd_run.cpp \
           $$PWD/stripcsv.cpp
