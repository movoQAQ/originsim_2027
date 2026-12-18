#include <iostream>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/plugin/Register.hh>
#include <sstream>
#include <string>
#include "RefereeUI.hh"
#include <cstring>
#include <QSharedMemory>
#include <QTimer>

using namespace gz;
using namespace gui;

RefereeUI::RefereeUI() : Plugin()
{
    this->watchTimer = new QTimer(this);
    connect(this->watchTimer, &QTimer::timeout, this, &RefereeUI::checkSharedMemory);
    this->watchTimer->start(100);  // 100ms 轮询
}

RefereeUI::~RefereeUI()
{
    if (shared_memory.isAttached())
    {
        shared_memory.detach();
    }
}

void RefereeUI::LoadConfig(const tinyxml2::XMLElement *_pluginElem)
{
    if (!_pluginElem)
        return;

    auto labelElem = _pluginElem->FirstChildElement("label");
    auto msgElem = _pluginElem->FirstChildElement("msg");
    auto maxValue = _pluginElem->FirstChildElement("maxValue");
    auto defaultValue = _pluginElem->FirstChildElement("default");
    this->label = labelElem->GetText();

    if (labelElem && labelElem->GetText())
    {
        if (maxValue && maxValue->GetText())
        {
            this->maxValue = std::stod(maxValue->GetText());
            this->labelScreen = (std::string(labelElem->GetText()) + "  /  " + std::string(maxValue->GetText())).c_str();
        }
        else
        {
            this->labelScreen = (std::string(labelElem->GetText()) + "  /  100").c_str();
        }
        emit LabelChanged();
        emit MaxValueChanged();
    }

    if (defaultValue && defaultValue->GetText())
    {
        this->defaultValue = std::stod(defaultValue->GetText());
    }
    else
    {
        this->defaultValue = this->maxValue;
    }
    emit defaultValueChanged();

    // 创建共享内存
    if (shared_memory.isAttached())
    {
        shared_memory.detach();
    }

    if (msgElem && msgElem->GetText())
    {
        shared_memory.setKey(QString::fromStdString(std::string(msgElem->GetText())));
    }
    else
    {
        shared_memory.setKey(QString::fromStdString(std::string(labelElem->GetText())));
    }

    if (!shared_memory.create(sizeof(int)))
    {
        if (!shared_memory.attach())
        {
            std::cerr << "Failed to create/attach shared memory: " << shared_memory.errorString().toStdString() << std::endl;
        }
    }

    std::cout << std::string(labelElem->GetText()) << "\tMax Value:\t" << this->maxValue << "\tDefault Value:\t" << this->defaultValue << std::endl;

    // 设置默认值
    shared_memory.lock();
    memcpy(shared_memory.data(), &(this->defaultValue), sizeof(int));
    shared_memory.unlock();

    this->lastValue = this->defaultValue;  // 初始化 lastValue

    auto modelNameElem = _pluginElem->FirstChildElement("model_name");
    auto boxPoseElem = _pluginElem->FirstChildElement("box_pose");
    auto boxSizeElem = _pluginElem->FirstChildElement("box_size");
    auto boxColorElem = _pluginElem->FirstChildElement("box_color");
    auto worldNameElem = _pluginElem->FirstChildElement("world_name");

    if (worldNameElem && worldNameElem->GetText())
    {
        this->worldName = worldNameElem->GetText();
    }
    if (boxColorElem && boxColorElem->GetText())
    {
        this->boxColor = boxColorElem->GetText();
    }
    if (modelNameElem && modelNameElem->GetText() &&
        boxPoseElem && boxPoseElem->GetText() &&
        boxSizeElem && boxSizeElem->GetText())
    {
        this->modelName = modelNameElem->GetText();
        this->boxPose = boxPoseElem->GetText();
        this->boxSize = boxSizeElem->GetText();
        this->hasBoxObstacle = true;
        this->boxSpawned = false;
        if (this->defaultValue > 0)
        {
            this->syncBoxObstacle(true);
        }
    }
}

void RefereeUI::syncBoxObstacle(bool active)
{
    if (!this->hasBoxObstacle || active == this->boxSpawned)
    {
        return;
    }

    if (active)
    {
        std::ostringstream sdf;
        sdf << "<sdf version='1.7'>"
            << "<model name='" << this->modelName << "'>"
            << "<static>true</static>"
            << "<pose>" << this->boxPose << "</pose>"
            << "<link name='link'>"
            << "<collision name='collision'><geometry><box><size>"
            << this->boxSize
            << "</size></box></geometry></collision>"
            << "<visual name='visual'><geometry><box><size>"
            << this->boxSize
            << "</size></box></geometry>"
            << "<material>"
            << "<ambient>" << this->boxColor << "</ambient>"
            << "<diffuse>" << this->boxColor << "</diffuse>"
            << "<specular>0.1 0.1 0.1 1</specular>"
            << "</material></visual>"
            << "</link>"
            << "</model>"
            << "</sdf>";

        gz::msgs::EntityFactory req;
        req.set_sdf(sdf.str());
        req.set_allow_renaming(false);

        const std::string service = "/world/" + this->worldName + "/create";
        const std::string nameCopy = this->modelName;
        std::function<void(const gz::msgs::Boolean &, const bool)> cb =
            [nameCopy](const gz::msgs::Boolean &reply, const bool result)
        {
            if (!result || !reply.data())
            {
                std::cerr << "[RefereeUI] Failed to spawn blocker model: "
                          << nameCopy << std::endl;
            }
        };
        this->gzNode.Request(service, req, cb);
        this->boxSpawned = true;
    }
    else
    {
        gz::msgs::Entity req;
        req.set_name(this->modelName);
        req.set_type(gz::msgs::Entity::MODEL);

        const std::string service = "/world/" + this->worldName + "/remove";
        const std::string nameCopy = this->modelName;
        std::function<void(const gz::msgs::Boolean &, const bool)> cb =
            [nameCopy](const gz::msgs::Boolean &reply, const bool result)
        {
            if (!result || !reply.data())
            {
                std::cerr << "[RefereeUI] Failed to remove blocker model: "
                          << nameCopy << std::endl;
            }
        };
        this->gzNode.Request(service, req, cb);
        this->boxSpawned = false;
    }
}

void RefereeUI::OnSlider(int _value)
{
    if (shared_memory.isAttached())
    {
        shared_memory.lock();
        memcpy(shared_memory.data(), &_value, sizeof(int));
        shared_memory.unlock();
    }
    this->syncBoxObstacle(_value > 0);
}


void RefereeUI::checkSharedMemory()
{
    if (!shared_memory.isAttached())
        return;

    shared_memory.lock();
    int currentValue = 0;
    memcpy(&currentValue, shared_memory.constData(), sizeof(int));
    shared_memory.unlock();

    if (currentValue != this->lastValue)
    {
        this->lastValue = currentValue;
        this->defaultValue = currentValue;
        this->syncBoxObstacle(currentValue > 0);
        emit defaultValueChanged();
    }
}

// Register plugin
GZ_ADD_PLUGIN(RefereeUI, gz::gui::Plugin)
