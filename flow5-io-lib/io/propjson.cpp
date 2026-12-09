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


#include <cmath>

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>

#include <propjson.h>


namespace
{
    QString const KEYS = "name, hub_m, axis, diameter_m, hub_diameter_m, rotation, thrust_N, torque_Nm, CT, CP, rpm";

    bool readNumber(QJsonObject const &obj, QString const &key, QString const &who, double &value, QString &error)
    {
        QJsonValue const v = obj.value(key);
        if(!v.isDouble() || !std::isfinite(v.toDouble()))
        {
            error = QString("%1: \"%2\" must be a finite number").arg(who, key);
            return false;
        }
        value = v.toDouble();
        return true;
    }

    bool readVector(QJsonObject const &obj, QString const &key, QString const &who, Vector3d &vec, QString &error)
    {
        QJsonValue const v = obj.value(key);
        QJsonArray const a = v.toArray();
        if(!v.isArray() || a.size()!=3 || !a.at(0).isDouble() || !a.at(1).isDouble() || !a.at(2).isDouble())
        {
            error = QString("%1: \"%2\" must be an array of 3 numbers [x, y, z]").arg(who, key);
            return false;
        }
        vec.set(a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble());
        return true;
    }

    bool readProp(QJsonObject const &obj, int index, PropDef &prop, QString &error)
    {
        prop = PropDef();
        QString who = QString("propeller %1").arg(index+1);
        if(obj.contains("name"))
        {
            if(!obj.value("name").isString())
            {
                error = who + ": \"name\" must be a string";
                return false;
            }
            prop.m_Name = obj.value("name").toString().toStdString();
            who += " '" + obj.value("name").toString() + "'";
        }

        QSet<QString> const known = {"name", "hub_m", "axis", "diameter_m", "hub_diameter_m", "rotation", "thrust_N", "torque_Nm", "CT", "CP", "rpm"};
        for(QString const &key : obj.keys())
        {
            if(!known.contains(key))
            {
                error = QString("%1: unknown key \"%2\"; allowed keys: %3").arg(who, key, KEYS);
                return false;
            }
        }

        for(QString const key : {"hub_m", "diameter_m"})
        {
            if(!obj.contains(key))
            {
                error = QString("%1: missing \"%2\"").arg(who, key);
                return false;
            }
        }
        if(!readVector(obj, "hub_m", who, prop.m_Hub, error)) return false;
        if(obj.contains("axis") && !readVector(obj, "axis", who, prop.m_Axis, error)) return false;
        if(!readNumber(obj, "diameter_m", who, prop.m_Diameter_m, error)) return false;
        if(obj.contains("hub_diameter_m") && !readNumber(obj, "hub_diameter_m", who, prop.m_HubDiameter_m, error)) return false;
        if(obj.contains("rotation"))
        {
            double rot = 0.0;
            if(!readNumber(obj, "rotation", who, rot, error)) return false;
            if(rot!=1.0 && rot!=-1.0)
            {
                error = QString("%1: \"rotation\" is %2; expected 1 (right-handed about the thrust axis) or -1").arg(who).arg(rot);
                return false;
            }
            prop.m_Rotation = int(rot);
        }

        bool const bThrust = obj.contains("thrust_N") || obj.contains("torque_Nm");
        bool const bCoefs  = obj.contains("CT") || obj.contains("CP") || obj.contains("rpm");
        if(bThrust==bCoefs)
        {
            error = who + ": give either \"thrust_N\" (and \"torque_Nm\") or \"CT\", \"CP\" and \"rpm\"";
            return false;
        }
        if(bThrust)
        {
            prop.m_Mode = PropDef::ThrustTorque;
            if(!obj.contains("thrust_N"))
            {
                error = who + ": missing \"thrust_N\"";
                return false;
            }
            if(!readNumber(obj, "thrust_N", who, prop.m_Thrust_N, error)) return false;
            if(obj.contains("torque_Nm") && !readNumber(obj, "torque_Nm", who, prop.m_Torque_Nm, error)) return false;
        }
        else
        {
            prop.m_Mode = PropDef::Coefficients;
            for(QString const key : {"CT", "CP", "rpm"})
            {
                if(!obj.contains(key))
                {
                    error = QString("%1: missing \"%2\"").arg(who, key);
                    return false;
                }
            }
            if(!readNumber(obj, "CT", who, prop.m_CT, error)) return false;
            if(!readNumber(obj, "CP", who, prop.m_CP, error)) return false;
            if(!readNumber(obj, "rpm", who, prop.m_rpm, error)) return false;
        }

        std::string err;
        if(!prop.check(err))
        {
            error = QString("%1: %2").arg(who, QString::fromStdString(err));
            return false;
        }
        return true;
    }

    QJsonArray vectorJson(Vector3d const &v)
    {
        return QJsonArray({v.x, v.y, v.z});
    }
}


bool propjson::fromJson(QByteArray const &json, std::vector<PropDef> &props, QString &error)
{
    error.clear();
    QJsonParseError perr;
    QJsonDocument const doc = QJsonDocument::fromJson(json, &perr);
    if(perr.error!=QJsonParseError::NoError)
    {
        error = QString("invalid JSON at offset %1: %2").arg(perr.offset).arg(perr.errorString());
        return false;
    }

    QJsonArray array;
    if(doc.isArray()) array = doc.array();
    else if(doc.isObject() && doc.object().value("propellers").isArray() && doc.object().keys().size()==1)
        array = doc.object().value("propellers").toArray();
    else
    {
        error = "expected {\"propellers\": [...]} or an array of propellers";
        return false;
    }

    std::vector<PropDef> read;
    for(int i=0; i<array.size(); i++)
    {
        if(!array.at(i).isObject())
        {
            error = QString("propeller %1: expected an object {...}").arg(i+1);
            return false;
        }
        PropDef prop;
        if(!readProp(array.at(i).toObject(), i, prop, error)) return false;
        read.push_back(prop);
    }
    props = read;
    return true;
}


bool propjson::readFile(QString const &path, std::vector<PropDef> &props, QString &error)
{
    QFile file(path);
    if(!file.open(QIODevice::ReadOnly))
    {
        error = QString("could not open the propeller file %1: %2").arg(path, file.errorString());
        return false;
    }
    if(!fromJson(file.readAll(), props, error))
    {
        error = QString("propeller file %1: %2").arg(path, error);
        return false;
    }
    return true;
}


QByteArray propjson::toJson(std::vector<PropDef> const &props)
{
    QJsonArray array;
    for(PropDef const &prop : props)
    {
        QJsonObject obj;
        if(!prop.m_Name.empty()) obj["name"] = QString::fromStdString(prop.m_Name);
        obj["hub_m"] = vectorJson(prop.m_Hub);
        obj["axis"] = vectorJson(prop.m_Axis);
        obj["diameter_m"] = prop.m_Diameter_m;
        obj["hub_diameter_m"] = prop.m_HubDiameter_m;
        obj["rotation"] = prop.m_Rotation;
        if(prop.m_Mode==PropDef::ThrustTorque)
        {
            obj["thrust_N"] = prop.m_Thrust_N;
            obj["torque_Nm"] = prop.m_Torque_Nm;
        }
        else
        {
            obj["CT"] = prop.m_CT;
            obj["CP"] = prop.m_CP;
            obj["rpm"] = prop.m_rpm;
        }
        array.append(obj);
    }
    QJsonObject root;
    root["propellers"] = array;
    return QJsonDocument(root).toJson(QJsonDocument::Indented);
}
