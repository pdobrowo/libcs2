/**
 * Copyright (c) 2015-2026 Przemysław Dobrowolski
 *
 * This file is part of the Configuration Space Library (libcs2), a library
 * for creating configuration spaces of various motion planning problems.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef LINELISTMESH_H
#define LINELISTMESH_H

#include "mesh.h"
#include <boost/shared_ptr.hpp>
#include <vector>
#include <QVector3D>

class Line
{
public:
    Line()
    {
    }

    Line(const QVector3D &vertexA, const QVector3D &vertexB)
    {
        m_vertex[0] = vertexA;
        m_vertex[1] = vertexB;
    }

    const QVector3D &vertex(size_t i) const
    {
        return m_vertex[i];
    }

private:
    QVector3D m_vertex[2];
};

typedef std::vector<Line> LineList;
typedef boost::shared_ptr<LineList> LineListPtr;

class LineListMesh
    : public Mesh
{
public:
    LineListMesh(QOpenGLWidget *gl, LineListPtr lineList);

private:
    LineListPtr m_lineList;

    void drawLineList();

protected:
    virtual void drawMesh();
};

typedef boost::shared_ptr<LineListMesh> LineListMeshPtr;

#endif // LINELISTMESH_H
