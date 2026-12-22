#include "panel.hpp"
#include "../../common/ui_theme.hpp"
#include "../../common/rviz_window.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QStringList>
#include <QSignalBlocker>
#include <QPainter>
#include <QEvent>
#include <QGroupBox>
#include <QGridLayout>
#include <QPlainTextEdit>
#include <QScrollArea>
#include <QToolButton>
#include <QStyle>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/window_manager_interface.hpp>
#include <cmath>
#include <unistd.h>

namespace piper_servo_tracking {
namespace {
// Status and numeric text must never resize RViz's dock. Paint a single line
// within the width chosen by the user; QLabel retains the complete text.
class StableLabel : public QLabel {
public:
  explicit StableLabel(const QString &text,QWidget *parent=nullptr):QLabel(text,parent){
    setTextFormat(Qt::PlainText);setWordWrap(false);setMinimumWidth(0);
    setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    setFixedHeight(fontMetrics().height()+4);
  }
  QSize sizeHint()const override{return QSize(0,fontMetrics().height()+4);}
  QSize minimumSizeHint()const override{return sizeHint();}
protected:
  void changeEvent(QEvent *event)override{
    QLabel::changeEvent(event);
    if(event->type()==QEvent::FontChange || event->type()==QEvent::StyleChange)
      setFixedHeight(fontMetrics().height()+4);
  }
  void paintEvent(QPaintEvent *)override{
    QPainter painter(this);painter.setFont(font());
    painter.setPen(palette().color(isEnabled() ? QPalette::Active : QPalette::Disabled,foregroundRole()));
    painter.drawText(contentsRect(),alignment()|Qt::TextSingleLine,
      fontMetrics().elidedText(text(),Qt::ElideRight,contentsRect().width()));
  }
};

QString compactState(const QString &text){
  QString result=text.section('\n',0,0).simplified();
  // Keep the cause category visible, with full diagnostics available on hover.
  const int separator=result.indexOf(QChar(0xff1a));
  if(separator>0)result=result.left(separator);
  return result.size()>26 ? result.left(25)+QChar(0x2026) : result;
}
}
Panel::Panel(QWidget *parent):rviz_common::Panel(parent) {
  piper_ui::apply(this);
  setMinimumWidth(320);
  auto *layout=new QVBoxLayout(this);
  layout->setContentsMargins(8,8,8,8);layout->setSpacing(8);
  auto *command_area=new QWidget;
  command_area->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
  auto *command_layout=new QVBoxLayout(command_area);
  command_layout->setContentsMargins(0,0,0,0);command_layout->setSpacing(4);
  auto *header=new QHBoxLayout;header->setSpacing(12);
  auto *title=new QLabel("末端目标");title->setObjectName("title");
  mode_=new StableLabel("六轴伺服");mode_->setObjectName("muted");
  mode_->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
  header->addWidget(title);header->addWidget(mode_,1);command_layout->addLayout(header);
  state_=new piper_ui::StatusLabel("连接中…");state_->setObjectName("status");
  command_layout->addWidget(state_);
  stop_=new QPushButton("停止");stop_->setProperty("role","danger");
  stop_->setToolTip("软件停止；不代替物理急停");command_layout->addWidget(stop_);
  layout->addWidget(command_area);
  auto *divider=new QFrame;divider->setFrameShape(QFrame::HLine);layout->addWidget(divider);

  // The command area stays together; only the continuous work area scrolls.
  auto *scroll=new QScrollArea;scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Expanding);
  auto *content=new QWidget;auto *body=new QVBoxLayout(content);
  body->setContentsMargins(0,0,2,0);body->setSpacing(8);scroll->setWidget(content);
  layout->addWidget(scroll,1);
  auto *control_row=new QHBoxLayout;control_row->setSpacing(12);
  auto *control_title=new QLabel("控制方式");control_title->setObjectName("sectionTitle");
  control_row->addWidget(control_title);
  control_=new QComboBox;control_->addItems({"伺服","单点"});
  control_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
  control_->setToolTip("伺服：连续跟踪黄色目标。单点：先规划、后执行。切换模式会先停止当前动作并取消旧计划。");
  control_row->addWidget(control_,1);body->addLayout(control_row);
  flow_hint_=new QLabel("拖动三维目标，验证后点击开启跟踪。",content);
  flow_hint_->setObjectName("hint");flow_hint_->hide();
  visual_options_=new QWidget;
  auto *visual_layout=new QVBoxLayout(visual_options_);
  visual_layout->setContentsMargins(0,0,0,0);visual_layout->setSpacing(4);
  auto *visual_row=new QHBoxLayout;
  auto *visual_title=new QLabel("跟踪对象");visual_title->setObjectName("sectionTitle");
  visual_target_=new QComboBox;visual_target_->addItems({"棋盘格","ArUco 码"});
  visual_target_->setToolTip("停止并确认停稳后切换识别对象");
  visual_row->addWidget(visual_title);visual_row->addWidget(visual_target_,1);
  visual_layout->addLayout(visual_row);
  visual_id_row_=new QWidget;
  auto *id_layout=new QHBoxLayout(visual_id_row_);id_layout->setContentsMargins(0,0,0,0);
  visual_id_box_=new QSpinBox;visual_id_box_->setRange(-1,-1);visual_id_box_->setSpecialValueText("自动锁定");
  visual_id_box_->setToolTip("输入指定板号，或选 -1 自动锁定");
  id_layout->addWidget(new QLabel("跟踪 ID"));id_layout->addWidget(visual_id_box_,1);
  visual_layout->addWidget(visual_id_row_);
  visual_ids_=new StableLabel("等待 ArUco 观测");visual_ids_->setObjectName("muted");
  visual_layout->addWidget(visual_ids_);body->addWidget(visual_options_);
  start_=new QPushButton("开启跟踪");
  plan_=new QPushButton("规划");execute_=new QPushButton("执行");
  start_->setProperty("role","primary");execute_->setProperty("role","primary");
  plan_->setToolTip("从当前实测关节规划到黄色目标；只规划，不移动机械臂");
  execute_->setToolTip("执行已检查的单点计划；修改目标后需要重新规划");
  start_->setToolTip("保留已设置的目标，检查可达后开始连续跟踪；只有“重置目标”会对齐实际末端");
  for(auto *button:{start_,plan_,execute_,stop_}){
    button->setMinimumWidth(52);
    button->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
  }
  // Both modes use the natural button row height at the active font scale.
  actions_=new QStackedWidget;
  actions_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
  auto *servo_actions=new QWidget;auto *servo_layout=new QHBoxLayout(servo_actions);
  servo_layout->setContentsMargins(0,0,0,0);servo_layout->setSpacing(0);servo_layout->addWidget(start_);
  auto *point_actions=new QWidget;auto *point_layout=new QHBoxLayout(point_actions);
  point_layout->setContentsMargins(0,0,0,0);point_layout->setSpacing(8);
  point_layout->addWidget(plan_,1);point_layout->addWidget(execute_,1);
  actions_->addWidget(servo_actions);actions_->addWidget(point_actions);
  body->addWidget(actions_);
  auto *reset_row=new QHBoxLayout;reset_row->setSpacing(8);
  reset_=new QPushButton("重置目标");home_=new QPushButton("机械臂回零");
  for(auto *button:{reset_,home_}){
    button->setMinimumWidth(52);
    button->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);reset_row->addWidget(button,1);
  }
  body->addLayout(reset_row);
  reset_->setToolTip("停止跟踪，将目标对齐实际末端；不驱动机械臂");
  home_->setToolTip("停止跟踪，经关节规划回到六轴 0°；不重新标零、不自动使能");

  body->addSpacing(8);
  speed_label_=new StableLabel("速度 50%");speed_label_->setObjectName("sectionTitle");
  speed_limits_=new StableLabel("上限 — mm/s · — °/s");speed_limits_->setObjectName("muted");
  speed_limits_->setAlignment(Qt::AlignLeft|Qt::AlignVCenter);
  body->addWidget(speed_label_);body->addWidget(speed_limits_);
  slider_=new QSlider(Qt::Horizontal);slider_->setRange(10,100);slider_->setValue(50);
  body->addWidget(slider_);
  speed_limits_->setToolTip("TCP 线速度与角速度上限，非实时速度；还受关节软件上限限制");
  body->addSpacing(8);
  position_error_=new StableLabel("位置误差 — mm");position_error_->setObjectName("sectionTitle");
  orientation_error_=new StableLabel("姿态误差 — °");orientation_error_->setObjectName("sectionTitle");
  body->addWidget(position_error_);body->addWidget(orientation_error_);
  roll_error_=new StableLabel("相对滚转 — °");roll_error_->hide();
  roll_error_->setToolTip("绕工具轴的相对角度，仅供观察，五维跟踪允许自由滚转");
  body->addWidget(roll_error_);
  position_error_->setToolTip("目标虚影 TCP 与实际 TCP 的直线距离；远目标按限速逐步跟踪");
  orientation_error_->setToolTip("目标虚影 TCP 与实际 TCP 的三维最短旋转角，不是关节角；只平移目标时，姿态误差可为 0°");
  reach_=new StableLabel("目标：未检查");reach_->setObjectName("muted");body->addWidget(reach_);

  auto *details_button=new QToolButton;details_button->setText("显示与诊断");details_button->setCheckable(true);
  details_button->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);details_button->setArrowType(Qt::RightArrow);
  details_button->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);body->addWidget(details_button);
  auto *details=new QWidget;auto *details_layout=new QVBoxLayout(details);
  details->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
  details_layout->setContentsMargins(2,0,2,4);details_layout->setSpacing(8);
  auto *legend=new QHBoxLayout;legend->setSpacing(12);
  auto *target_legend=new QLabel("黄色：目标");target_legend->setObjectName("muted");
  auto *actual_legend=new QLabel("原色：实际");actual_legend->setObjectName("muted");
  legend->addWidget(target_legend);legend->addWidget(actual_legend);legend->addStretch();details_layout->addLayout(legend);
  show_=new QCheckBox("显示可达范围（近似）");show_->setChecked(true);details_layout->addWidget(show_);
  posture_=new StableLabel("姿态：等待反馈");details_layout->addWidget(posture_);
  state_detail_=new QPlainTextEdit;state_detail_->setReadOnly(true);
  state_detail_->setPlainText("等待任务连接；完整状态将在这里显示。");
  state_detail_->setFixedHeight(160);state_detail_->setMinimumWidth(0);
  state_detail_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);details_layout->addWidget(state_detail_);
  details->hide();body->addWidget(details);body->addStretch(1);
  connect(details_button,&QToolButton::toggled,this,[details_button,details,scroll](bool expanded){
    details->setVisible(expanded);details_button->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
    if(expanded)QTimer::singleShot(0,scroll,[scroll,details]{scroll->ensureWidgetVisible(details,0,8);});
  });
  connect(start_,&QPushButton::clicked,this,[this]{send("start");});
  connect(plan_,&QPushButton::clicked,this,[this]{send("plan");});
  connect(execute_,&QPushButton::clicked,this,[this]{send("execute");});
  connect(stop_,&QPushButton::clicked,this,[this]{send("stop");});
  connect(reset_,&QPushButton::clicked,this,[this]{send("reset");});
  connect(home_,&QPushButton::clicked,this,[this]{send("home");});
  connect(control_,QOverload<int>::of(&QComboBox::activated),this,[this](int index){sendMode(index==1);});
  connect(visual_target_,QOverload<int>::of(&QComboBox::activated),this,
    [this](int index){if((index==1)!=aruco_)selectVisualTarget(index==1,-1);});
  connect(visual_id_box_,&QSpinBox::editingFinished,this,[this]{
    if(aruco_ && visual_id_box_->isEnabled() && visual_id_box_->value()!=visual_id_)
      selectVisualTarget(true,visual_id_box_->value());
  });
  connect(slider_,&QSlider::valueChanged,this,[this](int value){
    speed_label_->setText(QString("速度 %1%").arg(value));
    updateSpeedLimits(value/100.);
    if(speed_){std_msgs::msg::Float64 msg;msg.data=value/100.;speed_->publish(msg);}
  });
  connect(show_,&QCheckBox::toggled,this,[this](bool value){
    if(workspace_){std_msgs::msg::Bool msg;msg.data=value;workspace_->publish(msg);}
  });
  connect(&timer_,&QTimer::timeout,this,[this]{
    if(!node_) return;
    executor_.spin_some(std::chrono::milliseconds(3));
    std_msgs::msg::Float64 msg;msg.data=node_->now().seconds();heartbeat_->publish(msg);
    const bool fresh=received_.isValid() && received_.elapsed()<800;
    updateControls(fresh);
    if(!fresh){
      setState("连接中断 / 等待任务");
      position_error_->setText("位置误差 — mm");
      orientation_error_->setText("姿态误差 — °");
      roll_error_->hide();
      linear_speed_base_=angular_speed_base_=-1.;
      speed_limits_->setToolTip("TCP 线速度与角速度上限，非实时速度；关节软件上限等待状态反馈");
      updateSpeedLimits(slider_->value()/100.);
    }
  });
  updateControls(false);
}
Panel::~Panel(){timer_.stop();}
void Panel::onInitialize(){
  node_=std::make_shared<rclcpp::Node>("servo_panel_"+std::to_string(getpid()),
    rclcpp::NodeOptions().use_global_arguments(false));
  executor_.add_node(node_);
  for(const auto &name:{"start","stop","reset","home","plan","execute"})clients_[name]=node_->create_client<std_srvs::srv::Trigger>(std::string("/piper_servo/")+name);
  mode_client_=node_->create_client<std_srvs::srv::SetBool>("/piper_servo/control_mode");
  visual_client_=node_->create_client<piper_servo_tracking::srv::SelectVisualTarget>("/piper_servo/vision/select_target");
  status_=node_->create_subscription<std_msgs::msg::String>("/piper_servo/status",rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr msg){receive(msg->data);});
  heartbeat_=node_->create_publisher<std_msgs::msg::Float64>("/piper_servo/panel/heartbeat",1);
  speed_=node_->create_publisher<std_msgs::msg::Float64>("/piper_servo/speed_scale",1);
  workspace_=node_->create_publisher<std_msgs::msg::Bool>("/piper_servo/workspace_visible",1);
  timer_.start(100);
}
void Panel::send(const std::string &name){
  if(!clients_.count(name) || !clients_[name]->service_is_ready()){setState("任务未连接");return;}
  clients_[name]->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future){
      const auto response=future.get();
      if(!response->success)setState(QString::fromStdString(response->message));
    });
}
void Panel::sendMode(bool point_mode){
  // Status is authoritative even when a request is rejected or delayed.
  {const QSignalBlocker blocker(control_);control_->setCurrentIndex(point_mode_ ? 1 : 0);}
  if(!mode_client_ || !mode_client_->service_is_ready()){setState("任务未连接");return;}
  auto request=std::make_shared<std_srvs::srv::SetBool::Request>();request->data=point_mode;
  switching_mode_=true;updateControls(true);
  mode_client_->async_send_request(request,
    [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future){
      switching_mode_=false;
      const auto response=future.get();
      if(!response->success)setState(QString::fromStdString(response->message));
      updateControls(received_.isValid() && received_.elapsed()<800);
    });
}
void Panel::selectVisualTarget(bool aruco,int id){
  using Select = piper_servo_tracking::srv::SelectVisualTarget;
  {const QSignalBlocker blocker(visual_target_);visual_target_->setCurrentIndex(aruco_ ? 1 : 0);}
  {const QSignalBlocker blocker(visual_id_box_);visual_id_box_->setValue(visual_id_);}
  if(!visual_selectable_ || visual_switching_)return;
  if(!visual_client_ || !visual_client_->service_is_ready()){setState("视觉目标服务未连接");return;}
  auto request=std::make_shared<Select::Request>();
  request->target_type=aruco ? "aruco" : "chessboard";
  request->marker_id=id;
  visual_switching_=true;updateControls(true);
  visual_client_->async_send_request(request,[this,aruco,id](rclcpp::Client<Select>::SharedFuture future){
    visual_switching_=false;
    const auto response=future.get();
    if(response->success){
      aruco_=aruco;visual_id_=id;
      {const QSignalBlocker blocker(visual_target_);visual_target_->setCurrentIndex(aruco_ ? 1 : 0);}
      {const QSignalBlocker blocker(visual_id_box_);visual_id_box_->setValue(visual_id_);}
    }else setState(QString::fromStdString(response->message));
    updateControls(received_.isValid() && received_.elapsed()<800);
  });
}
void Panel::updateControls(bool fresh){
  actions_->setCurrentIndex(point_mode_ ? 1 : 0);
  flow_hint_->setText(board_visit_ ? (preview_ ? "预览相机、TCP 和碰撞场景。" : "开始后，机械臂先到示教观察位。") :
    ideal_marker_ ? "拖球或箭头平移，两环调法向。黄色为目标，松手后制动。" :
    paired_display_ && !visual_mode_ ? "黄色预览最新拖动目标，验证通过后才跟踪。" :
    paired_display_ ? "黄色为当前目标，原色为同刻仿真反馈。" :
    visual_mode_ ? "点击开启跟踪，棋盘进入画面后自动跟随。" : point_mode_ ? "设置三维目标，先规划，再执行。" : "拖动三维目标，验证后点击开启跟踪。");
  const bool available=fresh && !active_ && !busy_ && !switching_mode_ && !visual_switching_;
  start_->setEnabled(available && !point_mode_ && !preview_);
  plan_->setEnabled(available && point_mode_);
  execute_->setEnabled(available && point_mode_ && plan_ready_);
  control_->setEnabled(fresh && !ideal_marker_ && !visual_mode_ && !switching_mode_);
  visual_options_->setVisible(visual_has_selection_);
  visual_id_row_->setVisible(aruco_);
  visual_ids_->setVisible(aruco_);
  visual_target_->setEnabled(available && visual_selectable_);
  visual_id_box_->setEnabled(available && visual_selectable_);
  reset_->setEnabled(fresh && !board_visit_);stop_->setEnabled(fresh);
  slider_->setEnabled(!board_visit_ || (available && !preview_));
  show_->setEnabled(!board_visit_ && !ideal_marker_);
  home_->setEnabled(fresh && !ideal_marker_ && !visual_mode_ && !busy_ && !switching_mode_);
}
void Panel::setState(const QString &summary,const QString &detail){
  const auto compact=compactState(summary);
  if(state_->text()!=compact)state_->setText(compact);
  const auto full=detail.isEmpty() ? summary : detail;
  state_->setToolTip(full);
  if(state_detail_->toPlainText()!=full)state_detail_->setPlainText(full);
  const QString tone=(summary.contains("异常") || summary.contains("失败") || summary.contains("中断") || summary.contains("超限"))
    ? "danger" : (summary.contains("暂停") || summary.contains("等待") || summary.contains("准备"))
    ? "warning" : (summary.contains("跟踪中") || summary.contains("已到位") || summary.contains("已开启")) ? "active" : "normal";
  if(state_->property("tone").toString()!=tone){
    state_->setProperty("tone",tone);state_->style()->unpolish(state_);state_->style()->polish(state_);
  }
}
void Panel::updateSpeedLimits(double scale){
  const bool fresh=received_.isValid() && received_.elapsed()<800;
  const auto format_limit=[scale,fresh](double base,double conversion,int precision){
    if(!fresh || !std::isfinite(base) || base<0. || !std::isfinite(scale) || scale<=0.)return QString("—");
    return QString::number(base*scale*conversion,'f',precision);
  };
  speed_limits_->setText(QString("上限 %1 mm/s · %2°/s")
    .arg(format_limit(linear_speed_base_,1000.,0))
    .arg(format_limit(angular_speed_base_,180./std::acos(-1.),1)));
}
void Panel::receive(const std::string &json){
  const auto object=QJsonDocument::fromJson(QByteArray::fromStdString(json)).object();
  if(object.isEmpty())return;
  board_visit_=object["board_visit"].toBool();
  preview_=board_visit_ && object["preview"].toBool();
  ideal_marker_=object["mode"].toString()=="sim" && object["ideal_marker"].toBool();
  visual_mode_=board_visit_ || object.contains("visual_branch");
  paired_display_=object["mode"].toString()=="sim" && object["sim_tracking_display"].toBool();
  if(paired_display_ && !display_result_){
    display_result_=node_->create_subscription<msg::SimTrackingResult>("/piper_servo/sim/displayed_tracking",1,
      [this](msg::SimTrackingResult::ConstSharedPtr frame){display_frame_=frame;});
  }else if(!paired_display_ && display_result_){
    display_result_.reset();
    display_frame_.reset();
  }
  start_->setText(board_visit_ ? "开始任务" : "开启跟踪");
  received_.restart();active_=object["active"].toBool();busy_=object["busy"].toBool();
  point_mode_=object["control_mode"].toString()=="point";plan_ready_=object["plan_ready"].toBool();
  {const QSignalBlocker blocker(control_);control_->setCurrentIndex(point_mode_ ? 1 : 0);}
  visual_has_selection_=object.contains("visual_target_type");
  visual_selectable_=object["visual_target_selectable"].toBool();
  if(!visual_switching_){
    aruco_=object["visual_target_type"].toString()=="aruco";
    visual_id_=object["visual_requested_id"].toInt(-1);
    const QSignalBlocker target_blocker(visual_target_), id_blocker(visual_id_box_);
    visual_target_->setCurrentIndex(aruco_ ? 1 : 0);
    visual_id_box_->setRange(-1,object["visual_aruco_count"].toInt()-1);
    if(!visual_id_box_->hasFocus() || !visual_id_box_->isEnabled())visual_id_box_->setValue(visual_id_);
  }
  if(aruco_){
    QStringList ids;
    for(const auto value:object["visual_detected_ids"].toArray())ids.append(QString::number(value.toInt()));
    const auto locked=object["visual_locked_id"];
    const auto detail=(locked.isDouble() ? QString("锁定 %1").arg(locked.toInt()) : QString("未锁定"))+
      (ids.isEmpty() ? QString(" · 未识别到码") : " · 可见 "+ids.join("、"));
    visual_ids_->setText(detail);
    visual_ids_->setToolTip(object["visual_aruco_dictionary"].toString()+"\n"+detail);
  }
  updateControls(true);
  // A constant button label avoids changing size hints when tracking starts.
  const bool normal=object["position_normal"].toBool() && !point_mode_ && !visual_mode_ && !board_visit_;
  mode_->setText((object["mode"].toString()=="real" ? "实机 · " : "纯仿真 · ")+QString(
    board_visit_ ? "四板模拟采摘" : visual_mode_ ? "视觉伺服" : point_mode_ ? "单点运动" : normal ? "五维伺服" : "六轴伺服"));
  execute_->setToolTip("执行已检查的单点计划；修改目标或速度后需要重新规划");
  const auto state_text=object["state"].toString();
  const auto feedback_error=object["feedback_error"].toString();
  QStringList bound_axes;
  for(const auto value:object["feedback_bounds"].toArray()){
    auto joint=value.toObject()["joint"].toString();
    if(joint.startsWith("joint"))joint="J"+joint.mid(5);
    if(!joint.isEmpty())bound_axes.append(joint);
  }
  QString vision_detail;
  if(visual_mode_){
    const auto center=object["tcp_center_m"].toArray();
    if(center.size()==3)
      vision_detail=QString("\nTCP 横向偏移 X %1 mm，Y %2 mm | 图像年龄 %3 ms")
        .arg(center[0].toDouble()*1000.,0,'f',1).arg(center[1].toDouble()*1000.,0,'f',1)
        .arg(object["age_s"].toDouble()*1000.,0,'f',0);
    vision_detail+="\nGuard "+object["guard_state"].toString()+"  "+object["input_detail"].toString();
  }
  setState(!object["feedback_accepted"].toBool() && !bound_axes.isEmpty()
    ? "反馈超限 "+bound_axes.join(" / ") : state_text,
    state_text+vision_detail+(feedback_error.isEmpty() ? QString() : "\n"+feedback_error));
  const auto reach_text=object["reachability"].toString();
  reach_->setText("目标："+(reach_text.contains("关节角超出模型限位") ? QString("反馈超限") : reach_text));
  reach_->setToolTip(reach_text);
  const auto format_error=[](const QJsonValue &value,double threshold,int decimals){
    if(!value.isDouble() || !std::isfinite(value.toDouble()) || value.toDouble()<0.)
      return QString("—");
    const double error=value.toDouble();
    if(error>0. && error<threshold)
      return QString("<%1").arg(threshold,0,'f',decimals);
    return QString::number(error,'f',decimals);
  };
  QJsonObject errors=object;
  if(paired_display_){
    errors=QJsonObject();
    if((active_ || normal) && display_frame_ && display_frame_->has_target &&
        (node_->now()-rclcpp::Time(display_frame_->header.stamp)).seconds()<.18){
      errors["position_error_mm"]=display_frame_->position_error_mm;
      errors["orientation_error_deg"]=display_frame_->normal_error_deg;
      if(!display_frame_->solved && !normal)reach_->setText("黄模无可用逆解 · 请看目标环");
    }
  }
  position_error_->setText(QString(paired_display_ ? "同帧位置误差 %1 mm" : "位置误差 %1 mm")
    .arg(format_error(errors["position_error_mm"],paired_display_ ? .01 : .1,paired_display_ ? 2 : 1)));
  position_error_->setToolTip(paired_display_ && normal ?
    "最新目标球与本帧反馈 TCP 的距离。黄模仅预览，运动仍需独立验证。" : paired_display_ ?
    "仿真板工作点与同刻反馈 TCP 的距离。黄模无可用逆解时仍按目标环计算。"
    : "目标虚影 TCP 与实际 TCP 的直线距离");
  roll_error_->setVisible(normal);
  if(normal){
    const auto roll=object["roll_error_deg"];
    roll_error_->setText(roll.isDouble() ? QString("相对滚转 %1°").arg(roll.toDouble(),0,'f',2) : QString("相对滚转 — °"));
  }
  orientation_error_->setToolTip(paired_display_ && normal ? "最新目标与本帧反馈 TCP 的 +Z 夹角" :
    paired_display_ ? "仿真板法向与同刻反馈 TCP +Z 的夹角" :
    normal ? "目标与实际 TCP 的 +Z 夹角，黄色模型为含参考滚转的逆解预览" : "目标与实际 TCP 的三维最短旋转角");
  orientation_error_->setText(QString(paired_display_ ? "同帧法向误差 %1 °" : normal ? "法向误差 %1 °" : "姿态误差 %1 °")
    .arg(format_error(errors["orientation_error_deg"],.01,2)));
  const auto level=object["singularity_level"].toString();
  posture_->setVisible(level!="disabled");
  posture_->setText(level=="halt" ? "姿态：奇异区域" : level=="warning" ? "姿态：接近奇异" : level=="normal" ? "姿态：正常" : "姿态：等待反馈");
  posture_->setStyleSheet(level=="halt" ? "color:#bd3030" : level=="warning" ? "color:#b47800" : "");
  posture_->setToolTip(object["singularity_condition"].isDouble() ? QString("雅可比条件数 %1").arg(object["singularity_condition"].toDouble(),0,'f',1) : "雅可比条件数不可用或趋于无穷");
  const auto status_scale=object["speed_scale"];
  {
    const QSignalBlocker blocker(slider_);
    slider_->setMaximum(board_visit_ ? static_cast<int>(std::floor(object["speed_scale_limit"].toDouble(status_scale.toDouble(.2))*100.+1e-8)) : 100);
  }
  slider_->setToolTip(board_visit_ ? "任务停止时可调整下一轮速度，上限由 speed_scale_limit 设置" : "调整速度比例");
  const auto base_limit=[&status_scale](const QJsonValue &value){
    if(!status_scale.isDouble() || !std::isfinite(status_scale.toDouble()) || status_scale.toDouble()<=0. ||
       !value.isDouble() || !std::isfinite(value.toDouble()) || value.toDouble()<0.)return -1.;
    return value.toDouble()/status_scale.toDouble();
  };
  linear_speed_base_=base_limit(object["linear_speed_limit_mps"]);
  angular_speed_base_=base_limit(object["angular_speed_limit_radps"]);
  const auto joint_limits=object["joint_velocity_limits_radps"].toArray();
  QStringList joint_text;
  if(joint_limits.size()==6)for(const auto value:joint_limits){
    if(!value.isDouble() || !std::isfinite(value.toDouble()) || value.toDouble()<0.){joint_text.clear();break;}
    joint_text.append(QString::number(value.toDouble(),'f',2));
  }
  speed_limits_->setToolTip("TCP 线速度与角速度上限，非实时速度；还受关节软件上限限制"+
    (joint_text.size()==6 ? QString("\n关节软件上限 J1–J6：%1 rad/s").arg(joint_text.join(" / ")) : QString()));
  if(!slider_->isSliderDown()){
    const QSignalBlocker blocker(slider_);
    slider_->setValue(qRound(object["speed_scale"].toDouble(.5)*100));
    speed_label_->setText(QString("速度 %1%").arg(slider_->value()));
  }
  updateSpeedLimits(slider_->value()/100.);
  const QSignalBlocker blocker(show_);show_->setChecked(object["workspace_visible"].toBool(true));
}
// Same compatibility fix as the project's multi-point display, without depending on that task.
class TimeCompatibleGroup: public rviz_common::DisplayGroup {
public:
  void load(const rviz_common::Config &config)override{
    rviz_common::DisplayGroup::load(config);
    bool fit=false;config.mapGetBool("Fit Window On Startup",&fit);
    if(auto *manager=context_->getWindowManager())
      piper_ui::prepareRvizWindow(qobject_cast<QMainWindow *>(manager->getParentWindow()),fit);
  }
  void save(rviz_common::Config config)const override{
    rviz_common::DisplayGroup::save(config);
    config.mapSetValue("Fit Window On Startup",false);
  }
  void update(float wall_dt,float ros_dt)override{
#ifdef PIPER_RVIZ_NANOSECOND_DELTA
    wall_dt*=1e-9f;ros_dt*=1e-9f;
#endif
    rviz_common::DisplayGroup::update(wall_dt,ros_dt);
  }
};
}
PLUGINLIB_EXPORT_CLASS(piper_servo_tracking::Panel,rviz_common::Panel)
PLUGINLIB_EXPORT_CLASS(piper_servo_tracking::TimeCompatibleGroup,rviz_common::Display)
