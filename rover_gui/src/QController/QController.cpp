#include "QController.hpp"
#include "QControllerDrawing.hpp"
#include <QMetaObject>
#include <QPixmap>
#include <vector>
#include "rover_lib2/helpers/constants.hpp"

QController::QController(std::shared_ptr<rclcpp::Node> guiNode_, QWidget* parent_):
    QWidget(parent_),
    _node(std::move(guiNode_))
{
    _ui.setupUi(this);

    connect(_ui.drawingWidget, &QControllerDrawing::coordinatesClicked, _ui.label_2, &QLabel::setText);

    _joySub = _node->create_subscription<rover_msgs::msg::Joy>(
        "/base/joy/secondary_formatted",
        QOS_DEFAULT,
        [this](const rover_msgs::msg::Joy& msg)
        {
            QMetaObject::invokeMethod(
                this,
                [this, joyData = std::vector<float>(msg.joy_data.begin(), msg.joy_data.end())]()
                {
                    if (joyData.size() < rover_msgs::msg::Joy::MAX)
                    {
                        return;
                    }

                    _ui.drawingWidget->setJoyData(joyData);
                },
                Qt::QueuedConnection);
        });

    connect(_ui.comboBox, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index_)
    {
        _ui.drawingWidget->setActiveController(index_);

        QString iconPath;
        switch (index_)
        {
            case 1:
                iconPath = QStringLiteral(":/icons/Logitech_Controller.svg");
                break;
            case 2:
                iconPath = QStringLiteral(":/icons/XBox_Controller.svg");
                break;
            case 0:
            default:
                iconPath = QStringLiteral(":/icons/PS4_Controller.svg");
                break;
        }

        _ui.label->setPixmap(QPixmap(iconPath));
    });
}