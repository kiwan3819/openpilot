#include "selfdrive/ui/qt/widgets/ssh_keys.h"

#include "selfdrive/common/params.h"
#include "selfdrive/ui/qt/api.h"
#include "selfdrive/ui/qt/widgets/input.h"

SshControl::SshControl() : ButtonControl("SSH 키", "", "주의: 입력한 GitHub 계정에 등록된 모든 공개키로 이 기기의 SSH 접속이 허용됩니다. 반드시 본인의 GitHub 아이디만 입력하세요.") {
  username_label.setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  username_label.setStyleSheet("color: #aaaaaa");
  hlayout->insertWidget(1, &username_label);

  QObject::connect(this, &ButtonControl::clicked, [=]() {
    if (text() == "추가") {
      QString username = InputDialog::getText("GitHub 아이디 입력", this);
      if (username.length() > 0) {
        setText("로딩 중");
        setEnabled(false);
        getUserKeys(username);
      }
    } else {
      params.remove("GithubUsername");
      params.remove("GithubSshKeys");
      refresh();
    }
  });

  refresh();
}

void SshControl::refresh() {
  QString param = QString::fromStdString(params.get("GithubSshKeys"));
  if (param.length()) {
    username_label.setText(QString::fromStdString(params.get("GithubUsername")));
    setText("삭제");
  } else {
    username_label.setText("");
    setText("추가");
  }
  setEnabled(true);
}

void SshControl::getUserKeys(const QString &username) {
  HttpRequest *request = new HttpRequest(this, false);
  QObject::connect(request, &HttpRequest::requestDone, [=](const QString &resp, bool success) {
    if (success) {
      if (!resp.isEmpty()) {
        params.put("GithubUsername", username.toStdString());
        params.put("GithubSshKeys", resp.toStdString());
      } else {
        ConfirmationDialog::alert(QString("'%1' 계정에 등록된 SSH 키가 없습니다.").arg(username), this);
      }
    } else {
      if (request->timeout()) {
        ConfirmationDialog::alert("요청 시간이 초과되었습니다.", this);
      } else {
        ConfirmationDialog::alert(QString("'%1' GitHub 계정을 찾을 수 없습니다.").arg(username), this);
      }
    }

    refresh();
    request->deleteLater();
  });

  request->sendRequest("https://github.com/" + username + ".keys");
}
