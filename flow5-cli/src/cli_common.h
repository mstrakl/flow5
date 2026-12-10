/****************************************************************************

    flow5 application
    Copyright (C) 2025 André Deperrois 
    
    This file is part of flow5.

    flow5 is free software: you can redistribute it and/or modify it
    under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License,
    or (at your option) any later version.

    flow5 is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty
    of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
    See the GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with flow5.
    If not, see <https://www.gnu.org/licenses/>.


*****************************************************************************/


#pragma once

/**
 * Shared types and helpers of the flow5-cli commands.
 * Every command returns a Result: a JSON object for stdout and an exit code.
 * Human-readable messages go to Context::err (stderr), never to stdout.
 */

#include <QByteArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QMap>
#include <QStringList>
#include <QTextStream>

#include <api/enums_objects.h>

class Foil;

namespace cli
{
    constexpr int EXIT_SUCCEEDED = 0;  /**< the command did what was asked */
    constexpr int EXIT_FAILED    = 1;  /**< the command was understood but could not be carried out */
    constexpr int EXIT_USAGE     = 2;  /**< wrong command line */

    struct Result
    {
        int code = EXIT_SUCCEEDED;
        QJsonObject json;           /**< the command's payload; run() adds "ok", "flow5_version" and the error */
        QString error;              /**< set when code != EXIT_SUCCEEDED */
    };

    inline Result fail(QString const &msg)       {Result r; r.code=EXIT_FAILED; r.error=msg; return r;}
    inline Result usageError(QString const &msg) {Result r; r.code=EXIT_USAGE;  r.error=msg; return r;}

    /** What a command can write besides its result */
    struct Context
    {
        explicit Context(QTextStream &errStream) : err(errStream) {}

        QTextStream &err;            /**< stderr: log and human messages */
        QStringList warnings;        /**< reported in the "warnings" array of the JSON output */

        /** A number for the JSON output; NaN and infinity are replaced by null and reported as a warning, never written silently */
        QJsonValue num(double value, QString const &what);
    };

    /** Command line of one command: positional arguments, "--option value" pairs and flags */
    struct ParsedArgs
    {
        QStringList positionals;
        QMap<QString, QString> options;  /**< option name (with dashes) -> value */
        QStringList flags;               /**< flags that were present */

        bool hasFlag(QString const &name) const {return flags.contains(name);}
    };

    /**
     * Splits the arguments. Unknown options, missing option values and repeated options are errors.
     * @return an empty string if the arguments are valid, otherwise the error message
     */
    QString parseArgs(QStringList const &args, QStringList const &valueOptions, QStringList const &flagOptions, ParsedArgs &parsed);

    /** Checks the number of positional arguments; returns an error message or an empty string */
    QString checkPositionals(ParsedArgs const &parsed, int expected, QString const &description);

    /** Sets SI units (m, kg, m/s, m2, N, N.m, Pa, kg.m2) explicitly: the XML files are written and read in the current units */
    void setSI();

    /** Frees all objects of the global object stores on destruction, as the library requires on exit */
    struct ObjectGuard
    {
        ObjectGuard();
        ~ObjectGuard();
    };

    /**
     * Loads a project into the (emptied) object stores. The loader's warnings (e.g. a corrupt or newer viscous extension
     * block) are appended to warnings. @return an error message, or an empty string on success
     */
    QString loadProjectFile(QString const &path, QStringList &warnings);

    /** Names of the planes in the object stores, for error messages */
    QString planeNamesList();

    /** Names of the polars of a plane, for error messages */
    QString polarNamesList(std::string const &planeName);

    /** Number of operating points of the object stores that belong to this plane and polar */
    int countPolarPOpps(std::string const &planeName, std::string const &polarName);

    /** The flow5 version as "major.minor", from fl5core.h */
    QString versionString();

    /** True if both paths designate the same existing file (symbolic and hard links included) */
    bool sameFile(QString const &a, QString const &b);

    /** Writes the data to a temporary file first, then moves it to the path; an existing file is overwritten. @return false and err on failure */
    bool writeFileAtomic(QString const &path, QByteArray const &data, QString &err);

    /**
     * Saves the project of the object stores to a temporary file first, then moves it to the requested name,
     * so that a failure never leaves a truncated project under that name. An existing file is overwritten.
     * @return an error message, or an empty string on success
     */
    QString saveProjectAtomic(QString const &path);

    /** Polar type as "T1".."T8" (T1 to T4 for foil polars: fixed speed, fixed lift, rubber chord, fixed alpha) */
    QString polarTypeName(xfl::enumPolarType type);

    /** The properties of a foil as JSON, with the keys of "info": nodes, thickness, camber, TE gap, flaps (fractions of the chord) */
    QJsonObject foilJson(Context &ctx, Foil const *pFoil);

    // the commands
    Result cmdInfo(QStringList const &args, Context &ctx);
    Result cmdPlaneGet(QStringList const &args, Context &ctx);
    Result cmdPlanePut(QStringList const &args, Context &ctx);
    Result cmdFoil(QString const &sub, QStringList const &args, Context &ctx);
    Result cmdPolarGet(QStringList const &args, Context &ctx);
    Result cmdPolarPut(QStringList const &args, Context &ctx);
    Result cmdRunPolar(QStringList const &args, Context &ctx);
    Result cmdModes(QStringList const &args, Context &ctx);

    /** The sub-commands of "foil", for the dispatcher and the help */
    QStringList foilSubcommands();
}
