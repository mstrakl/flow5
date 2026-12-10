/****************************************************************************
 *
 * 	flow5 application
 *
 * 	Copyright (C) 2025 André Deperrois
 *
 *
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

 *
 *****************************************************************************/


#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <elasticio.h>


namespace
{
    bool isIgnoredKey(QString const &key)
    {
        return key.startsWith('_') || key=="comment";
    }

    /** Reads an array of numbers, or a single number (a constant) */
    bool readNumberArray(QJsonObject const &o, QString const &key, QString const &where, std::vector<double> &values, QString &error)
    {
        if(!o.contains(key))
        {
            error = where + QString(": missing \"%1\" (array of numbers)").arg(key);
            return false;
        }
        QJsonValue const v = o.value(key);
        values.clear();
        if(v.isDouble())
        {
            values.push_back(v.toDouble());
            return true;
        }
        if(!v.isArray())
        {
            error = where + QString(": \"%1\" must be an array of numbers").arg(key);
            return false;
        }
        QJsonArray const a = v.toArray();
        for(int i=0; i<a.size(); i++)
        {
            if(!a.at(i).isDouble())
            {
                error = where + QString(": \"%1\"[%2] is not a number").arg(key).arg(i);
                return false;
            }
            values.push_back(a.at(i).toDouble());
        }
        return true;
    }
}


bool io::readElasticModel(QString const &filePath, ElasticModel &model, QString &error)
{
    QFile file(filePath);
    if(!file.open(QIODevice::ReadOnly))
    {
        error = QString("structure file %1: cannot be read (%2)").arg(filePath, file.errorString());
        return false;
    }
    ElasticModel m;
    if(!parseElasticModel(file.readAll(), filePath, m, error)) return false;
    m.m_FilePath = filePath.toStdString();
    model = m;
    return true;
}


bool io::parseElasticModel(QByteArray const &json, QString const &sourceName, ElasticModel &model, QString &error)
{
    QString const where0 = "structure file " + sourceName;
    QJsonParseError perr;
    QJsonDocument const doc = QJsonDocument::fromJson(json, &perr);
    if(perr.error!=QJsonParseError::NoError)
    {
        error = where0 + QString(": invalid JSON at offset %1: %2").arg(perr.offset).arg(perr.errorString());
        return false;
    }
    if(!doc.isObject())
    {
        error = where0 + ": expected a JSON object {\"wings\": [...]}";
        return false;
    }
    QJsonObject const root = doc.object();
    for(QString const &key : root.keys())
    {
        if(key!="wings" && !isIgnoredKey(key))
        {
            error = where0 + QString(": unknown key \"%1\"; expected \"wings\"").arg(key);
            return false;
        }
    }
    if(!root.value("wings").isArray() || root.value("wings").toArray().isEmpty())
    {
        error = where0 + ": \"wings\" must be a non-empty array of wing objects";
        return false;
    }

    ElasticModel m;
    QJsonArray const wings = root.value("wings").toArray();
    for(int iw=0; iw<wings.size(); iw++)
    {
        QString where = where0 + QString(", wings[%1]").arg(iw);
        if(!wings.at(iw).isObject())
        {
            error = where + ": expected an object";
            return false;
        }
        QJsonObject const o = wings.at(iw).toObject();
        for(QString const &key : o.keys())
        {
            if(key!="name" && key!="x_ea_over_c" && key!="y_m" && key!="GJ_Nm2" && key!="EI_Nm2" && !isIgnoredKey(key))
            {
                error = where + QString(": unknown key \"%1\"; expected name, x_ea_over_c, y_m, GJ_Nm2, EI_Nm2").arg(key);
                return false;
            }
        }
        WingStiffness w;
        if(!o.value("name").isString() || o.value("name").toString().isEmpty())
        {
            error = where + ": missing \"name\" (the wing's name in the plane)";
            return false;
        }
        w.m_WingName = o.value("name").toString().toStdString();
        where += " (\"" + o.value("name").toString() + "\")";
        if(o.contains("x_ea_over_c"))
        {
            if(!o.value("x_ea_over_c").isDouble())
            {
                error = where + ": \"x_ea_over_c\" must be a number";
                return false;
            }
            w.m_xEA_c = o.value("x_ea_over_c").toDouble();
        }
        if(!readNumberArray(o, "y_m",    where, w.m_y_m,    error)) return false;
        if(!readNumberArray(o, "GJ_Nm2", where, w.m_GJ_Nm2, error)) return false;
        if(!readNumberArray(o, "EI_Nm2", where, w.m_EI_Nm2, error)) return false;
        // a single number is a constant over the table's stations
        if(w.m_GJ_Nm2.size()==1 && w.m_y_m.size()>1) w.m_GJ_Nm2.assign(w.m_y_m.size(), w.m_GJ_Nm2.front());
        if(w.m_EI_Nm2.size()==1 && w.m_y_m.size()>1) w.m_EI_Nm2.assign(w.m_y_m.size(), w.m_EI_Nm2.front());
        m.m_Wings.push_back(w);
    }

    std::string checkErr;
    if(!m.check(checkErr))
    {
        error = where0 + ": " + QString::fromStdString(checkErr);
        return false;
    }
    model = m;
    return true;
}


QByteArray io::elasticModelToJson(ElasticModel const &model)
{
    auto toArray = [](std::vector<double> const &values)
    {
        QJsonArray a;
        for(double v : values) a.append(v);
        return a;
    };

    QJsonArray wings;
    for(WingStiffness const &w : model.m_Wings)
    {
        QJsonObject o;
        o["name"]        = QString::fromStdString(w.m_WingName);
        o["x_ea_over_c"] = w.m_xEA_c;
        o["y_m"]         = toArray(w.m_y_m);
        o["GJ_Nm2"]      = toArray(w.m_GJ_Nm2);
        o["EI_Nm2"]      = toArray(w.m_EI_Nm2);
        wings.append(o);
    }
    QJsonObject root;
    root["wings"] = wings;
    return QJsonDocument(root).toJson(QJsonDocument::Indented);
}
