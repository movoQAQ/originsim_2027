#include "tf_shift_panel.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <yaml-cpp/yaml.h>

#include <QDockWidget>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMainWindow>
#include <QScrollArea>
#include <QSizePolicy>

#include <map_server/msg/dynamic_health.hpp>
#include <rviz_common/display_context.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <string>

namespace tf_shift_panel
{

    DirectionalControlWidget::DirectionalControlWidget(QWidget *parent)
        : QWidget(parent)
    {

        setFixedSize(132, 132);
        setMouseTracking(true);
        setFocusPolicy(Qt::StrongFocus);
        XYR_memory_list.setKey(QString::fromStdString("direction"));
    }

    DirectionalControlWidget::~DirectionalControlWidget()
    {
        if (XYR_memory_list.isAttached())
        {
            XYR_memory_list.detach();
        }
    }

    bool DirectionalControlWidget::eventFilter(QObject *obj, QEvent *event)
    {
        if (obj != this)
            return QWidget::eventFilter(obj, event);

        if (event->type() == QEvent::KeyPress)
        {
            QKeyEvent *keyEvent = static_cast<QKeyEvent *>(event);
            keyPressEvent(keyEvent);
            return true;
        }
        else if (event->type() == QEvent::KeyRelease)
        {
            QKeyEvent *keyEvent = static_cast<QKeyEvent *>(event);
            keyReleaseEvent(keyEvent);
            return true;
        }
        return QWidget::eventFilter(obj, event);
    }

    void DirectionalControlWidget::forcePublishValues(double x, double y, double yaw)
    {
        if (writeDirection(x, y, yaw))
        {
            emit directionChanged();
            setFocus();
            std::cout << "Force published TF params: X=" << x
                      << " Y=" << y << " Rotation=" << yaw << std::endl;
        }
    }

    void DirectionalControlWidget::paintEvent(QPaintEvent *event)
    {
        Q_UNUSED(event);
        QPainter painter(this);
        painter.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);

        QPoint centerPoint = rect().center();
        double radius = (std::min(width(), height()) - 12) / 2.0;
        drawRect_ = QRectF(centerPoint.x() - radius, centerPoint.y() - radius,
                           radius * 2, radius * 2);
        double arcHeight = radius / 2.0;

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor("#EAEAEA"));
        painter.drawEllipse(drawRect_);

        transShaped[0] = gradientArc(45.0, 90.0, arcHeight);
        transShaped[1] = gradientArc(225.0, 90.0, arcHeight);
        transShaped[2] = gradientArc(135.0, 90.0, arcHeight);
        transShaped[3] = gradientArc(315.0, 90.0, arcHeight);

        painter.setBrush(QColor("#D0D0D0"));
        for (auto &path : transShaped)
        {
            painter.drawPath(path);
        }

        double centerRadius = radius / 2.0;
        centerRect_ = QRectF(centerPoint.x() - centerRadius,
                             centerPoint.y() - centerRadius,
                             centerRadius * 2, centerRadius * 2);

        ccwPath_ = createSemiCircle(false);
        cwPath_ = createSemiCircle(true);

        painter.setBrush((pressedBtn_ == PressBtnType::CCW) ? QColor(0, 0, 0, 63) : QColor("#D0D0D0"));
        painter.drawPath(ccwPath_);

        painter.setBrush((pressedBtn_ == PressBtnType::CW) ? QColor(0, 0, 0, 63) : QColor("#D0D0D0"));
        painter.drawPath(cwPath_);

        painter.setPen(QPen(Qt::black, 2));
        QFont font = painter.font();
        font.setPixelSize(std::max(11, static_cast<int>(radius * 0.24)));
        painter.setFont(font);

        painter.drawText(QRectF(drawRect_.x(), centerRect_.y(), radius / 2, radius),
                         Qt::AlignCenter, "<");
        painter.drawText(QRectF(centerRect_.x(), drawRect_.y(), radius, radius / 2),
                         Qt::AlignCenter, "^");
        painter.drawText(QRectF(centerRect_.topRight().x(), centerRect_.topRight().y(),
                                radius / 2, radius),
                         Qt::AlignCenter, ">");
        painter.drawText(QRectF(centerRect_.bottomLeft().x(),
                                centerRect_.bottomLeft().y(), radius, radius / 2),
                         Qt::AlignCenter, "v");

        font.setPixelSize(std::max(14, static_cast<int>(radius * 0.34)));
        painter.setFont(font);
        painter.drawText(cwPath_.boundingRect(), Qt::AlignCenter, "↻");
        painter.drawText(ccwPath_.boundingRect(), Qt::AlignCenter, "↺");

        if (pressedBtn_ != PressBtnType::None &&
            (pressedBtn_ != PressBtnType::CCW && pressedBtn_ != PressBtnType::CW))
        {
            painter.setBrush(QColor(0, 0, 0, 63));
            int index = static_cast<int>(pressedBtn_) - 3;
            if (index >= 0 && index < 4)
            {
                painter.drawPath(transShaped[index]);
            }
        }
    }

    void DirectionalControlWidget::mousePressEvent(QMouseEvent *event)
    {
        if (event->button() == Qt::LeftButton)
        {
            QPoint point = event->pos();

            if (isPointInPath(point, ccwPath_))
            {
                pressedBtn_ = PressBtnType::CCW;
                createTwist(2, 0.017);
                emit directionChanged();
            }
            else if (isPointInPath(point, cwPath_))
            {
                pressedBtn_ = PressBtnType::CW;
                createTwist(2, -0.017);
                emit directionChanged();
            }
            else if (isPointInCircle(point, drawRect_.toRect()))
            {
                QPoint center = drawRect_.center().toPoint();
                double angle = atan2(point.y() - center.y(), point.x() - center.x());
                angle = -angle * (180.0 / M_PI);
                if (angle < 0)
                    angle += 360.0;

                if (angle < 45 || angle >= 315)
                {
                    pressedBtn_ = PressBtnType::Right;
                    createTwist(1, -0.05);
                    emit directionChanged();
                }
                else if (angle >= 45 && angle < 135)
                {
                    pressedBtn_ = PressBtnType::Up;
                    createTwist(0, 0.05);
                    emit directionChanged();
                }
                else if (angle >= 135 && angle < 225)
                {
                    pressedBtn_ = PressBtnType::Left;
                    createTwist(1, 0.05);
                    emit directionChanged();
                }
                else if (angle >= 225 && angle < 315)
                {
                    pressedBtn_ = PressBtnType::Down;
                    createTwist(0, -0.05);
                    emit directionChanged();
                }
            }
            update();
        }
        QWidget::mousePressEvent(event);
    }

    void DirectionalControlWidget::keyPressEvent(QKeyEvent *event)
    {
        switch (event->key())
        {
        case Qt::Key_W:
            pressedBtn_ = PressBtnType::Up;
            createTwist(0, 0.05);
            emit directionChanged();
            break;
        case Qt::Key_S:
            pressedBtn_ = PressBtnType::Down;
            createTwist(0, -0.05);
            emit directionChanged();
            break;
        case Qt::Key_A:
            pressedBtn_ = PressBtnType::Left;
            createTwist(1, 0.05);
            emit directionChanged();
            break;
        case Qt::Key_D:
            pressedBtn_ = PressBtnType::Right;
            createTwist(1, -0.05);
            emit directionChanged();
            break;
        case Qt::Key_Q:
            pressedBtn_ = PressBtnType::CCW;
            createTwist(2, 0.017);
            emit directionChanged();
            break;
        case Qt::Key_E:
            pressedBtn_ = PressBtnType::CW;
            createTwist(2, -0.017);
            emit directionChanged();
            break;
        default:
            QWidget::keyPressEvent(event);
            return;
        }

        update();
    }

    void DirectionalControlWidget::mouseReleaseEvent(QMouseEvent *event)
    {
        if (pressedBtn_ != PressBtnType::None)
        {
            pressedBtn_ = PressBtnType::None;
            update();
        }
        QWidget::mouseReleaseEvent(event);
    }

    void DirectionalControlWidget::keyReleaseEvent(QKeyEvent *event)
    {
        Q_UNUSED(event);
        pressedBtn_ = PressBtnType::None;
        update();
    }

    bool DirectionalControlWidget::isPointInCircle(const QPoint &point, const QRect &rect)
    {
        QPoint center = rect.center();
        int dx = point.x() - center.x();
        int dy = point.y() - center.y();
        return (dx * dx + dy * dy) <= (rect.width() / 2 * rect.width() / 2);
    }

    bool DirectionalControlWidget::isPointInPath(const QPoint &point, const QPainterPath &path)
    {
        return path.contains(point);
    }

    QPainterPath DirectionalControlWidget::gradientArc(double startAngle, double angleLength, double arcHeight)
    {
        QPainterPath path;
        path.arcMoveTo(drawRect_, startAngle);
        path.arcTo(drawRect_, startAngle, angleLength);

        QPainterPath innerPath;
        innerPath.addEllipse(drawRect_.adjusted(arcHeight, arcHeight, -arcHeight, -arcHeight));

        return path - innerPath;
    }

    QPainterPath DirectionalControlWidget::createSemiCircle(bool left)
    {
        QPainterPath path;
        QRectF baseRect = centerRect_.adjusted(2, 2, -2, -2);

        if (left)
        {
            path.arcMoveTo(baseRect, 90);
            path.arcTo(baseRect, 90, 180);
        }
        else
        {
            path.arcMoveTo(baseRect, 270);
            path.arcTo(baseRect, 270, 180);
        }
        path.closeSubpath();
        return path;
    }

    void DirectionalControlWidget::createTwist(int switchXYR, double delta)
    {
        if (ensureSharedMemoryAttached())
        {

            XYR_memory_list.lock();

            double *data = static_cast<double *>(XYR_memory_list.data());
            if (data)
            {
                data[switchXYR] += delta;
            }
            XYR_memory_list.unlock();
        }
        else
        {
            std::cerr << "Failed to attach shared memory: " << XYR_memory_list.errorString().toStdString() << std::endl;
        }
    }

    bool DirectionalControlWidget::ensureSharedMemoryAttached()
    {
        if (XYR_memory_list.isAttached())
        {
            return true;
        }

        if (XYR_memory_list.attach())
        {
            return true;
        }

        if (XYR_memory_list.create(sizeof(double) * QSharedMemoryLen))
        {
            XYR_memory_list.lock();
            double *data = static_cast<double *>(XYR_memory_list.data());
            if (data)
            {
                data[0] = directionArray[0];
                data[1] = directionArray[1];
                data[2] = directionArray[2];
            }
            XYR_memory_list.unlock();
            return true;
        }

        if (XYR_memory_list.error() == QSharedMemory::AlreadyExists && XYR_memory_list.attach())
        {
            return true;
        }

        std::cerr << "Failed to attach/create shared memory: "
                  << XYR_memory_list.errorString().toStdString() << std::endl;
        return false;
    }

    bool DirectionalControlWidget::writeDirection(double x, double y, double yaw)
    {
        if (!ensureSharedMemoryAttached())
        {
            return false;
        }

        XYR_memory_list.lock();
        double *data = static_cast<double *>(XYR_memory_list.data());
        if (!data)
        {
            XYR_memory_list.unlock();
            std::cerr << "Shared memory data is null" << std::endl;
            return false;
        }

        data[0] = x;
        data[1] = y;
        data[2] = yaw;
        directionArray[0] = x;
        directionArray[1] = y;
        directionArray[2] = yaw;
        XYR_memory_list.unlock();
        return true;
    }

    Rviz2Panel::Rviz2Panel(QWidget *parent)
        : rviz_common::Panel(parent)
    {
        auto *outerLayout = new QVBoxLayout(this);
        outerLayout->setContentsMargins(0, 0, 0, 0);
        outerLayout->setSpacing(0);

        auto *scrollArea = new QScrollArea(this);
        scrollArea->setWidgetResizable(true);
        scrollArea->setFrameShape(QFrame::NoFrame);
        scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        scrollArea->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        scrollArea->setMinimumHeight(80);
        setMinimumHeight(80);

        auto *contentWidget = new QWidget(scrollArea);
        auto *layout = new QVBoxLayout(contentWidget);
        layout->setContentsMargins(6, 6, 6, 6);
        layout->setSpacing(6);

        controlWidget_ = new DirectionalControlWidget(contentWidget);
        xSpinBox_ = new QDoubleSpinBox(contentWidget);
        ySpinBox_ = new QDoubleSpinBox(contentWidget);
        rotationSpinBox_ = new QDoubleSpinBox(contentWidget);
        forceYamlButton_ = new QPushButton("强制发布", contentWidget);
        forceYamlButton_->setToolTip("将当前输入的 X/Y/Rotation 写入 map->odom 发布参数");

        for (QDoubleSpinBox *spin_box : {xSpinBox_, ySpinBox_, rotationSpinBox_})
        {
            spin_box->setRange(-10000.0, 10000.0);
            spin_box->setDecimals(6);
            spin_box->setSingleStep(0.05);
            spin_box->setMinimumWidth(90);
        }
        rotationSpinBox_->setSingleStep(0.017);

        auto *inputLayout = new QFormLayout();
        inputLayout->setContentsMargins(0, 0, 0, 0);
        inputLayout->setHorizontalSpacing(6);
        inputLayout->setVerticalSpacing(4);
        inputLayout->addRow("X", xSpinBox_);
        inputLayout->addRow("Y", ySpinBox_);
        inputLayout->addRow("Rot", rotationSpinBox_);

        auto *rightControlLayout = new QVBoxLayout();
        rightControlLayout->setContentsMargins(0, 0, 0, 0);
        rightControlLayout->setSpacing(6);
        rightControlLayout->addLayout(inputLayout);
        rightControlLayout->addWidget(forceYamlButton_);
        rightControlLayout->addStretch();

        auto *topLayout = new QHBoxLayout();
        topLayout->setContentsMargins(0, 0, 0, 0);
        topLayout->setSpacing(8);
        topLayout->addWidget(controlWidget_, 0, Qt::AlignVCenter);
        topLayout->addLayout(rightControlLayout, 1);

        layout->addLayout(topLayout);
        buildPreflightUi(layout);
        layout->addStretch(1);

        scrollArea->setWidget(contentWidget);
        outerLayout->addWidget(scrollArea);

        controlWidget_->installEventFilter(controlWidget_);
        controlWidget_->setFocus();
        loadYamlConfigToInputs();

        connect(forceYamlButton_, &QPushButton::clicked, this, [this]() {
            controlWidget_->forcePublishValues(
                xSpinBox_->value(),
                ySpinBox_->value(),
                rotationSpinBox_->value());
        });

        preflightTimer_ = new QTimer(this);
        preflightTimer_->setInterval(static_cast<int>(checkPeriod_.count()));
        connect(preflightTimer_, &QTimer::timeout, this, [this]() {
            refreshPreflightUi();
        });
        preflightTimer_->start();
    }

    Rviz2Panel::~Rviz2Panel()
    {
        if (preflightTimer_ != nullptr)
        {
            preflightTimer_->stop();
        }
        refereeSub_.reset();
        serialConnectionTimeSub_.reset();
        cmdVelChassisSub_.reset();
        mapStatusSub_.reset();
        navStateSub_.reset();
        navFootprintSub_.reset();
        navServiceClients_.clear();
        node_.reset();
    }

    void Rviz2Panel::onInitialize()
    {
        // A saved QMainWindow state can override the order in Panels. Run
        // after layout restoration, including when ROS is not available.
        QTimer::singleShot(0, this, [this]() {
            QDockWidget *panelDock = nullptr;
            for (auto *parent = parentWidget(); parent != nullptr; parent = parent->parentWidget())
            {
                panelDock = qobject_cast<QDockWidget *>(parent);
                if (panelDock)
                    break;
            }
            if (!panelDock || panelDock->isFloating())
                return;

            auto *mainWindow = qobject_cast<QMainWindow *>(panelDock->window());
            auto *displaysDock = mainWindow
                ? mainWindow->findChild<QDockWidget *>("Displays") : nullptr;
            if (!displaysDock || displaysDock->isFloating() ||
                mainWindow->dockWidgetArea(panelDock) != Qt::LeftDockWidgetArea ||
                mainWindow->dockWidgetArea(displaysDock) != Qt::LeftDockWidgetArea ||
                panelDock->geometry().top() < displaysDock->geometry().top())
                return;

            mainWindow->splitDockWidget(panelDock, displaysDock, Qt::Vertical);
            mainWindow->resizeDocks({panelDock, displaysDock}, {290, 600}, Qt::Vertical);
        });

        auto node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
        if (!node_abstraction)
        {
            mapServerDetail_->setText("无法取得 RViz ROS 节点");
            navExecutorDetail_->setText("无法取得 RViz ROS 节点");
            serialDetail_->setText("无法取得 RViz ROS 节点");
            cmdVelDetail_->setText("无法取得 RViz ROS 节点");
            setLamp(mapServerLamp_, LampState::Error);
            setLamp(navExecutorLamp_, LampState::Error);
            setLamp(serialLamp_, LampState::Error);
            setLamp(cmdVelLamp_, LampState::Error);
            return;
        }

        node_ = node_abstraction->get_raw_node();
        initializeRosChecks();
        refreshPreflightUi();
    }

    void Rviz2Panel::buildPreflightUi(QVBoxLayout *layout)
    {
        auto *group = new QGroupBox("赛前自检", layout->parentWidget());
        auto *grid = new QGridLayout(group);
        grid->setColumnStretch(2, 1);
        grid->setContentsMargins(8, 6, 8, 6);
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(4);

        auto add_row = [grid, group](
                           int row,
                           const QString &name,
                           QLabel *&lamp,
                           QLabel *&detail) {
            lamp = new QLabel(group);
            lamp->setFixedSize(16, 16);
            lamp->setToolTip("灰色：检测中；绿色：正常；黄色：恢复中；红色：异常");
            setLamp(lamp, LampState::Unknown);

            auto *name_label = new QLabel(name, group);
            QFont font = name_label->font();
            font.setBold(true);
            name_label->setFont(font);

            detail = new QLabel("等待检测", group);
            detail->setWordWrap(true);
            detail->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
            detail->setTextInteractionFlags(Qt::TextSelectableByMouse);

            grid->addWidget(lamp, row, 0, Qt::AlignTop);
            grid->addWidget(name_label, row, 1, Qt::AlignTop);
            grid->addWidget(detail, row, 2, Qt::AlignTop);
        };

        add_row(0, "MapServer", mapServerLamp_, mapServerDetail_);
        add_row(1, "NavExecutor", navExecutorLamp_, navExecutorDetail_);
        add_row(2, "串口", serialLamp_, serialDetail_);
        add_row(3, "cmd_vel_chassis", cmdVelLamp_, cmdVelDetail_);

        layout->addWidget(group);
    }

    void Rviz2Panel::initializeRosChecks()
    {
        if (!node_)
        {
            return;
        }

        mapStatusSub_ = node_->create_subscription<map_server::msg::MapStatus>(
            "/map_server/status", rclcpp::QoS(1).reliable().transient_local(),
            [this](const map_server::msg::MapStatus::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                lastMapStatus_ = *msg;
                lastMapStatusTime_ = std::chrono::steady_clock::now();
                mapStatusReceived_ = true;
            });

        navStateSub_ = node_->create_subscription<std_msgs::msg::String>(
            "/nav_executor/state", rclcpp::QoS(1).reliable().transient_local(),
            [this](const std_msgs::msg::String::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                navState_ = msg->data;
                navStateReceived_ = true;
            });

        navFootprintSub_ = node_->create_subscription<visualization_msgs::msg::Marker>(
            "/nav_executor/footprint", rclcpp::QoS(1).reliable(),
            [this](const visualization_msgs::msg::Marker::SharedPtr) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                lastNavFootprintTime_ = std::chrono::steady_clock::now();
                navFootprintReceived_ = true;
            });

        for (const char *service : {
                 "/nav_executor/cancel", "/nav_executor/replan",
                 "/nav_executor/emergency_stop", "/nav_executor/reset_emergency_stop"})
        {
            navServiceClients_[service] = node_->create_client<std_srvs::srv::Trigger>(service);
        }

        refereeSub_ = node_->create_subscription<referee_msg::msg::Referee>(
            "/Referee",
            rclcpp::QoS(10),
            [this](const referee_msg::msg::Referee::SharedPtr) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                refereeReceived_ = true;
                lastRefereeTime_ = std::chrono::steady_clock::now();
            });

        serialConnectionTimeSub_ = node_->create_subscription<std_msgs::msg::Float64>(
            "/serial/connection_time",
            rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Float64::SharedPtr msg) {
                if (!std::isfinite(msg->data) || msg->data < 0.0)
                {
                    return;
                }
                std::lock_guard<std::mutex> lock(statusMutex_);
                serialConnectionTimeSeconds_ = msg->data;
                serialConnectionTimeLogged_ = false;
            });

        cmdVelChassisSub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel_chassis",
            rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(statusMutex_);
                cmdVelReceived_ = true;
                lastCmdVelTime_ = std::chrono::steady_clock::now();
                lastCmdVel_ = *msg;
            });
    }

    void Rviz2Panel::refreshPreflightUi()
    {
        if (!node_)
        {
            setLamp(mapServerLamp_, LampState::Unknown);
            setLamp(navExecutorLamp_, LampState::Unknown);
            setLamp(serialLamp_, LampState::Unknown);
            setLamp(cmdVelLamp_, LampState::Unknown);
            return;
        }

        const auto visible_nodes = getNodeNames();
        const auto now = std::chrono::steady_clock::now();

        bool map_status_received = false;
        map_server::msg::MapStatus map_status;
        std::chrono::steady_clock::time_point last_map_status;
        bool nav_state_received = false;
        std::string nav_state;
        bool nav_footprint_received = false;
        std::chrono::steady_clock::time_point last_nav_footprint;

        bool referee_received = false;
        double serial_connection_time = -1.0;
        bool serial_connection_time_logged = false;
        bool cmd_vel_received = false;
        std::chrono::steady_clock::time_point last_referee;
        std::chrono::steady_clock::time_point last_cmd_vel;
        geometry_msgs::msg::Twist last_cmd_vel_msg;

        {
            std::lock_guard<std::mutex> lock(statusMutex_);
            map_status_received = mapStatusReceived_;
            map_status = lastMapStatus_;
            last_map_status = lastMapStatusTime_;
            nav_state_received = navStateReceived_;
            nav_state = navState_;
            nav_footprint_received = navFootprintReceived_;
            last_nav_footprint = lastNavFootprintTime_;

            referee_received = refereeReceived_;
            serial_connection_time = serialConnectionTimeSeconds_;
            serial_connection_time_logged = serialConnectionTimeLogged_;
            cmd_vel_received = cmdVelReceived_;
            last_referee = lastRefereeTime_;
            last_cmd_vel = lastCmdVelTime_;
            last_cmd_vel_msg = lastCmdVel_;
        }

        std::vector<std::string> map_errors;
        if (!containsNode(visible_nodes, "/map_server"))
            map_errors.emplace_back("/map_server 未启动");
        if (!map_status_received)
            map_errors.emplace_back("尚未收到 /map_server/status");
        else
        {
            const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_map_status);
            if (age > mapStatusTimeout_)
                map_errors.push_back("/map_server/status 超时 " + std::to_string(age.count()) + " ms");
            if (map_status.derived_version == 0)
                map_errors.emplace_back("派生地图未就绪");
            if (!map_status.worker_error.empty())
                map_errors.push_back("地图计算异常: " + map_status.worker_error);
            if (map_status.health.map_error)
                map_errors.emplace_back("地图健康状态异常");
            if (map_status.health.cloud == map_server::msg::DynamicHealth::STALE ||
                map_status.health.cloud == map_server::msg::DynamicHealth::ERROR)
                map_errors.emplace_back("动态点云过期或异常");
        }
        setLamp(mapServerLamp_, map_errors.empty() ? LampState::Ok : LampState::Error);
        mapServerDetail_->setText(map_errors.empty()
            ? QString("派生地图版本 %1").arg(static_cast<qulonglong>(map_status.derived_version))
            : QString::fromStdString(joinLines(map_errors)));

        std::vector<std::string> nav_errors;
        for (const char *name : {
                 "/nav_executor", "/navigation_map_client", "/topology_planner"})
        {
            if (!containsNode(visible_nodes, name))
                nav_errors.push_back(std::string(name) + " 未启动");
        }
        for (const auto &service : navServiceClients_)
        {
            if (!service.second->service_is_ready())
                nav_errors.push_back(service.first + " 服务不可用");
        }
        if (!nav_footprint_received)
            nav_errors.emplace_back("尚未收到 /nav_executor/footprint");
        else
        {
            const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_nav_footprint);
            if (age > navFootprintTimeout_)
                nav_errors.push_back("/nav_executor/footprint 超时 " + std::to_string(age.count()) + " ms");
        }
        if (!nav_state_received)
            nav_errors.emplace_back("尚未收到 /nav_executor/state");

        LampState nav_lamp = LampState::Error;
        if (nav_errors.empty())
        {
            if (nav_state == "IDLE" || nav_state == "PLANNING" ||
                nav_state == "PATH_READY" || nav_state == "SUCCEEDED")
                nav_lamp = LampState::Ok;
            else if (nav_state == "RECOVERING" || nav_state == "RECOVERY_PENDING" ||
                     nav_state == "FAILED")
                nav_lamp = LampState::Warning;
            else
                nav_errors.push_back("导航状态异常: " + nav_state);
        }
        setLamp(navExecutorLamp_, nav_lamp);
        navExecutorDetail_->setText(nav_errors.empty()
            ? QString::fromStdString("状态 " + nav_state)
            : QString::fromStdString(joinLines(nav_errors)));

        std::vector<std::string> serial_errors;
        for (const auto &serial_node : serialNodes_)
        {
            if (!containsNode(visible_nodes, serial_node))
            {
                serial_errors.push_back(shortNodeName(serial_node) + " 未启动");
            }
        }

        if (!referee_received)
        {
            serial_errors.emplace_back("尚未收到 /Referee");
        }
        else
        {
            const auto age =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_referee);
            if (age > refereeTimeout_)
            {
                serial_errors.push_back(
                    "/Referee 超时 " + std::to_string(age.count()) + " ms");
            }
        }

        if (serial_errors.empty())
        {
            setLamp(serialLamp_, LampState::Ok);
            if (serial_connection_time >= 0.0)
            {
                serialDetail_->setText(
                    QString("收发节点正常，/Referee 持续更新，连接耗时 %1 s")
                        .arg(serial_connection_time, 0, 'f', 3));
                if (!serial_connection_time_logged)
                {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "串口判断正常：打开到首个有效 /Referee 用时 %.3f s",
                        serial_connection_time);
                    std::lock_guard<std::mutex> lock(statusMutex_);
                    serialConnectionTimeLogged_ = true;
                }
            }
            else
            {
                serialDetail_->setText("收发节点正常，/Referee 持续更新");
            }
        }
        else
        {
            {
                std::lock_guard<std::mutex> lock(statusMutex_);
                serialConnectionTimeSeconds_ = -1.0;
                serialConnectionTimeLogged_ = false;
            }
            setLamp(serialLamp_, LampState::Error);
            serialDetail_->setText(QString::fromStdString(joinLines(serial_errors)));
        }

        if (!cmd_vel_received)
        {
            setLamp(cmdVelLamp_, LampState::Error);
            cmdVelDetail_->setText("尚未收到 /cmd_vel_chassis");
        }
        else
        {
            const auto age =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_cmd_vel);
            if (age > cmdVelTimeout_)
            {
                setLamp(cmdVelLamp_, LampState::Error);
                cmdVelDetail_->setText(
                    QString("消息超时 %1 ms\nvx=%2  vy=%3  wz=%4")
                        .arg(age.count())
                        .arg(last_cmd_vel_msg.linear.x, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.linear.y, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.angular.z, 0, 'f', 2));
            }
            else
            {
                setLamp(cmdVelLamp_, LampState::Ok);
                cmdVelDetail_->setText(
                    QString("vx=%1  vy=%2  wz=%3")
                        .arg(last_cmd_vel_msg.linear.x, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.linear.y, 0, 'f', 2)
                        .arg(last_cmd_vel_msg.angular.z, 0, 'f', 2));
            }
        }
    }

    std::vector<std::string> Rviz2Panel::getNodeNames() const
    {
        std::vector<std::string> names;
        if (!node_)
        {
            return names;
        }

        try
        {
            const auto graph_names =
                node_->get_node_graph_interface()->get_node_names_and_namespaces();
            names.reserve(graph_names.size());
            for (const auto &item : graph_names)
            {
                const auto &name = item.first;
                const auto &node_namespace = item.second;
                if (node_namespace.empty() || node_namespace == "/")
                {
                    names.push_back("/" + name);
                }
                else if (node_namespace.back() == '/')
                {
                    names.push_back(node_namespace + name);
                }
                else
                {
                    names.push_back(node_namespace + "/" + name);
                }
            }
        }
        catch (const std::exception &ex)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(),
                *node_->get_clock(),
                5000,
                "Failed to query ROS graph: %s",
                ex.what());
        }
        return names;
    }

    bool Rviz2Panel::containsNode(
        const std::vector<std::string> &node_names,
        const std::string &expected_name)
    {
        return std::find(node_names.begin(), node_names.end(), expected_name) !=
               node_names.end();
    }

    std::string Rviz2Panel::shortNodeName(const std::string &full_name)
    {
        const auto pos = full_name.find_last_of('/');
        if (pos == std::string::npos || pos + 1 >= full_name.size())
        {
            return full_name;
        }
        return full_name.substr(pos + 1);
    }

    std::string Rviz2Panel::joinLines(const std::vector<std::string> &lines)
    {
        std::string result;
        for (std::size_t i = 0; i < lines.size(); ++i)
        {
            if (i != 0)
            {
                result += "\n";
            }
            result += lines[i];
        }
        return result;
    }

    void Rviz2Panel::setLamp(QLabel *lamp, LampState state)
    {
        if (lamp == nullptr)
        {
            return;
        }

        QString color = "#8a8a8a";
        if (state == LampState::Ok)
        {
            color = "#2ecc71";
        }
        else if (state == LampState::Warning)
        {
            color = "#f39c12";
        }
        else if (state == LampState::Error)
        {
            color = "#e74c3c";
        }

        lamp->setStyleSheet(
            QString("background-color: %1; border: 1px solid #555; border-radius: 8px;")
                .arg(color));
    }

    bool Rviz2Panel::loadYamlConfig(double &x, double &y, double &yaw) const
    {
        try
        {
            const std::string config_path =
                ament_index_cpp::get_package_share_directory("modify_map_to_odom") +
                "/config/config.yaml";
            const YAML::Node root = YAML::LoadFile(config_path);
            YAML::Node params;

            if (root["/**"])
            {
                params = root["/**"]["ros__parameters"];
            }
            else
            {
                params = root["ros__parameters"];
            }

            if (!params || !params["X"] || !params["Y"] || !params["Rotation"])
            {
                std::cerr << "Missing X/Y/Rotation in " << config_path << std::endl;
                return false;
            }

            x = params["X"].as<double>();
            y = params["Y"].as<double>();
            yaw = params["Rotation"].as<double>();
            return true;
        }
        catch (const std::exception &ex)
        {
            std::cerr << "Failed to load YAML TF params: " << ex.what() << std::endl;
            return false;
        }
    }

    void Rviz2Panel::loadYamlConfigToInputs()
    {
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
        if (!loadYamlConfig(x, y, yaw))
        {
            return;
        }

        xSpinBox_->setValue(x);
        ySpinBox_->setValue(y);
        rotationSpinBox_->setValue(yaw);
    }

}  // namespace tf_shift_panel

PLUGINLIB_EXPORT_CLASS(tf_shift_panel::Rviz2Panel, rviz_common::Panel)
