add_cus_dep('glo', 'gls', 0, 'makeglo2gls');
sub makeglo2gls {
  system("makeindex -s '$_[0]'.ist -t '$_[0]'.glg -o '$_[0]'.gls '$_[0]'.glo");
}

$clean_ext = "bbl glg glo gls ist ptc run.xml xdvipdfmx.log";

# xdvipdfmx doesn't write a log file, so tee its output to one
$xdvipdfmx = "internal xdvipdfmx_tee %R.xdvipdfmx.log -V 7 -o %D %O %S";
sub xdvipdfmx_tee {
  my ($log, @args) = @_;
  my $output = `xdvipdfmx @args 2>&1`;
  my $status = $?;
  print $output;
  open(my $fh, ">", $log) or return 1;
  print $fh $output;
  return $status;
}
