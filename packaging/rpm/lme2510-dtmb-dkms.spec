%global modname lme2510-dtmb
%global debug_package %{nil}

Name:           lme2510-dtmb-dkms
Version:        %{pkgversion}
Release:        1%{?dist}
Summary:        Linux DVB driver for LME2510C + LGS8GL5 + MAX2165 DTMB USB sticks (DKMS)
License:        GPL-2.0-only
URL:            %{homepage}
BuildArch:      noarch
Requires:       dkms
Requires:       gcc
Requires:       make
Recommends:     kernel-devel

%description
Kernel module lme2510_dtmb for USB 3344:1120 DTMB receivers built on the
Leaguer LME2510C bridge, Legend Silicon LGS8GL5 demodulator and Maxim
MAX2165 tuner. The bridge firmware is not included; see README.

%prep
%build

%install
cp -a %{stagedir}/. %{buildroot}/

%files
%license /usr/share/doc/%{name}/LICENSE
%doc /usr/share/doc/%{name}/README.md
/usr/src/%{modname}-%{srcversion}/
%config(noreplace) /etc/modprobe.d/lme2510-dtmb.conf

%post
dkms add -m %{modname} -v %{srcversion} >/dev/null 2>&1 || :
if dkms build -m %{modname} -v %{srcversion} && dkms install -m %{modname} -v %{srcversion}; then
    :
else
    echo "lme2510-dtmb: DKMS build failed (missing kernel-devel?)." >&2
    echo "Install kernel-devel for $(uname -r) and run: dkms install -m %{modname} -v %{srcversion}" >&2
fi
exit 0

%preun
dkms remove -m %{modname} -v %{srcversion} --all >/dev/null 2>&1 || :
exit 0
