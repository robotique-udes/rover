#include "QControllerDrawing.hpp"
#include <QRectF>
#include <initializer_list>
#include <QMouseEvent>
#include <QDebug>

QControllerDrawing::QControllerDrawing(QWidget* parent) : QWidget(parent)
{
    setAttribute(Qt::WA_TranslucentBackground);
    initButtons();
}

void QControllerDrawing::setJoyData(const std::vector<float>& data)
{
    _joyData = data;
    update();
}

void QControllerDrawing::setActiveController(int controllerId)
{
    if (_activeController == controllerId)
    {
        return;
    }

    _activeController = controllerId;
    update();
}

void QControllerDrawing::paintEvent(QPaintEvent* event)
{
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);

    if (_joyData.size() < rover_msgs::msg::Joy::MAX)
    {
        return;
    }

    for (const auto& btn : _buttons) {
        paintButton(painter, btn);
    }
}

void QControllerDrawing::paintButton(QPainter& painter, const ButtonOverlay& btn) const
{
    if (btn.joyIndex < 0 || static_cast<size_t>(btn.joyIndex) >= _joyData.size())
    {
        return;
    }

    const float value = _joyData[btn.joyIndex];
    if (value <= btn.threshold)
    {
        return;
    }

    const auto path = btn.pathsByController.constFind(_activeController);
    if (path == btn.pathsByController.cend())
    {
        return;
    }

    painter.setBrush(btn.activeColor);
    painter.setPen(QPen(btn.activeColor, btn.borderWidth));
    painter.drawPath(path.value());
}
void QControllerDrawing::mousePressEvent(QMouseEvent* event)
{
    const double x = event->position().x();
    const double y = event->position().y();

    // Coordonnées en pixels dans le widget + coordonnées normalisées (0.0 à 1.0)
    const double rx = (width() > 0) ? (x / width()) : 0.0;
    const double ry = (height() > 0) ? (y / height()) : 0.0;

    qDebug().nospace()
        << "Clic widget: (" << x << ", " << y << ")"
        << " | relatif: (" << QString::number(rx, 'f', 3)
        << ", " << QString::number(ry, 'f', 3) << ")";

    QWidget::mousePressEvent(event);
}
void QControllerDrawing::initButtons()
{
    _buttons.clear();

    const auto ellipse = [](const QRectF& rect)
    {
        QPainterPath path;
        path.addEllipse(rect);
        return path;
    };

    const auto polygon = [](std::initializer_list<QPointF> points)
    {
        QPainterPath path;
        if (points.size() == 0)
        {
            return path;
        }

        auto point = points.begin();
        path.moveTo(*point++);
        for (; point != points.end(); ++point)
        {
            path.lineTo(*point);
        }
        path.closeSubpath();
        return path;
    };

    const auto addButton = [this](int joyIndex, const QMap<int, QPainterPath>& pathsByController)
    {
        ButtonOverlay button;
        button.joyIndex = joyIndex;
        button.pathsByController = pathsByController;
        _buttons.append(button);
    };

    addButton(rover_msgs::msg::Joy::A,
              {{0, ellipse(QRectF(530, 150, 40, 40))},
               {1, ellipse(QRectF(610, 175, 36, 36))},
               {2, ellipse(QRectF(548, 162, 36, 36))}});
    addButton(rover_msgs::msg::Joy::B,
              {{0, ellipse(QRectF(570, 110, 40, 40))},
               {1, ellipse(QRectF(650, 175, 36, 36))},
               {2, ellipse(QRectF(588, 162, 36, 36))}});
    addButton(rover_msgs::msg::Joy::X,
              {{0, ellipse(QRectF(493, 110, 40, 40))},
               {1, ellipse(QRectF(650, 175, 36, 36))},
               {2, ellipse(QRectF(588, 162, 36, 36))}});
    addButton(rover_msgs::msg::Joy::Y,
              {{0, ellipse(QRectF(530, 73, 40, 40))},
               {1, ellipse(QRectF(650, 175, 36, 36))},
               {2, ellipse(QRectF(588, 162, 36, 36))}});
    addButton(rover_msgs::msg::Joy::CROSS_UP,
              {{0, polygon({{120, 75}, {155, 75}, {155, 105},
                            {137, 125}, {120, 105}})},
               {1, polygon({{106, 150}, {130, 150}, {130, 170}, {136, 180},
                            {118, 190}, {100, 180}, {106, 170}})},
               {2, polygon({{106, 150}, {130, 150}, {130, 170}, {136, 180},
                            {118, 190}, {100, 180}, {106, 170}})}});
    addButton(rover_msgs::msg::Joy::CROSS_DOWN,
              {{0, polygon({{137, 140}, {155, 155}, {155, 185},
                            {120, 185}, {120, 155}})},
               {1, polygon({{100, 190}, {118, 180}, {136, 190}, {130, 200},
                            {130, 226}, {106, 226}, {106, 200}})},
               {2, polygon({{100, 190}, {118, 180}, {136, 190}, {130, 200},
                            {130, 226}, {106, 226}, {106, 200}})}});
    addButton(rover_msgs::msg::Joy::CROSS_LEFT,
              {{0, polygon({{80, 110}, {115, 110}, {130, 130},
                            {115, 150}, {80, 150}})},
               {1, polygon({{60, 199}, {78, 190}, {96, 199}, {90, 208},
                            {96, 217}, {78, 226}, {60, 217}})},
               {2, polygon({{60, 199}, {78, 190}, {96, 199}, {90, 208},
                            {96, 217}, {78, 226}, {60, 217}})}});
    addButton(rover_msgs::msg::Joy::CROSS_RIGHT,
              {{0, polygon({{145, 130}, {165, 110}, {195, 110},
                            {195, 150}, {165, 150}})},
               {1, polygon({{140, 199}, {158, 190}, {176, 199}, {176, 217},
                            {158, 226}, {140, 217}, {146, 208}})},
               {2, polygon({{140, 199}, {158, 190}, {176, 199}, {176, 217},
                            {158, 226}, {140, 217}, {146, 208}})}});
}